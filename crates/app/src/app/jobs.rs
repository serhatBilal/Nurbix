//! CAM ▸ Machining job: the window of the project's job (see [`crate::job`]): what is machined
//! out of what, the setups and their operations, the toolpaths worked out and looked at move by
//! move, and the G-code of it all.

use super::speeds::{edge_rows, limit_rows, material_rows, op_speeds};
use super::NurbixApp;
use crate::controls::Chosen;
use crate::gpu::LineVertex;
use crate::i18n::{tf, tr, tr_said};
use crate::job::{
    self, Along, BlankShape, Depth, FacePick, Input, Job, Op, Pecking, Planned, Rotary, Setup,
    Spot, Stance, Turning, Way, What, Which, Zero, SIDES,
};
use crate::job_show::{axes, coarse, paths, shape, solid, tone, Player, Solid};
use crate::job_speeds::{set_all, Cutting};
use crate::model::refresh_cache;
use crate::tooling::{load_library, num, ToolDef, ToolKind};
use eframe::egui::{self, Color32, RichText};
use std::sync::Arc;

/// A job worked out: the job as it was, the bodies as they were, the outcome.
pub struct Outcome {
    job: Job,
    bodies: Vec<(u64, u64)>,
    pub planned: Arc<Planned>,
}

/// What is shown of a job in the viewport.
#[derive(Clone, Copy, PartialEq)]
pub struct Show {
    pub part: bool,
    pub material: bool,
    pub paths: bool,
    /// The material's colours tell what is done, left and gouged.
    pub compare: bool,
}

/// The window's state.
pub struct JobState {
    pub open: bool,
    /// The setup and the operation of it picked.
    pub setup: usize,
    pub op: Option<usize>,
    pub outcome: Option<Outcome>,
    pub show: Show,
    pub player: Option<Player>,
    pub playing: bool,
    pub speed: f64,
    /// The material and the lines drawn, and what they were drawn for.
    solid: Option<Solid>,
    lines: Vec<LineVertex>,
    drawn: Option<(usize, Option<usize>, Show)>,
    /// The job as the last undo step left it.
    pub rest: Option<Job>,
    library: Option<Vec<ToolDef>>,
}

impl Default for JobState {
    fn default() -> Self {
        JobState {
            open: false,
            setup: 0,
            op: None,
            outcome: None,
            show: Show {
                part: false,
                material: true,
                paths: true,
                compare: false,
            },
            player: None,
            playing: false,
            speed: 20.0,
            solid: None,
            lines: Vec::new(),
            drawn: None,
            rest: None,
            library: None,
        }
    }
}

/// What the window's buttons ask for.
enum Do {
    Work,
    Suggest,
    Drills,
    Speeds,
    Say(String),
    Save,
    Sheet,
    AddSetup([f64; 3], String),
    DropSetup(usize),
    MoveSetup(usize, bool),
    AddOp(What),
    DropOp(usize),
    MoveOp(usize, bool),
    Parts(bool),
    Holding(bool),
    BlankBody,
    PickSide,
    PickFaces(bool),
    Play,
    Close,
}

fn value(ui: &mut egui::Ui, label: &str, v: &mut f64, speed: f64, range: [f64; 2]) {
    crate::ui::named(ui, label);
    ui.add(
        egui::DragValue::new(v)
            .speed(speed)
            .range(range[0]..=range[1])
            .max_decimals(4),
    );
    ui.end_row();
}

/// One of a few things, as a row of a grid: side by side they would wrap over the row below.
/// Each with its name and what there is to say of it.
fn choose<T: Copy + PartialEq>(
    ui: &mut egui::Ui,
    (label, hint): (&str, &str),
    now: &mut T,
    of: &[(T, &str, &str)],
) {
    let name = crate::ui::named(ui, label);
    if !hint.is_empty() {
        name.on_hover_text(hint);
    }
    let shown = of.iter().find(|o| o.0 == *now).map_or("", |o| o.1);
    crate::ui::list(ui, label, 170.0)
        .selected_text(shown)
        .show_ui(ui, |ui| {
            for (v, name, more) in of {
                let item = ui.selectable_value(now, *v, *name);
                if !more.is_empty() {
                    item.on_hover_text(*more);
                }
            }
        });
    ui.end_row();
}

/// The name of a side, or its direction.
fn side_name(toward: [f64; 3]) -> String {
    let near = |d: &[f64; 3]| (0..3).all(|k| (d[k] - toward[k]).abs() < 1e-9);
    match SIDES.iter().find(|(_, d)| near(d)) {
        Some((n, _)) => tr(n).to_string(),
        None => format!("({:.3}, {:.3}, {:.3})", toward[0], toward[1], toward[2]),
    }
}

impl NurbixApp {
    /// The job's window opened; a project without a job gets an empty one with its first setup.
    pub(super) fn open_jobs(&mut self) {
        self.jobs.open = true;
        self.lathe.open = false;
        self.erode.open = false;
        if self.settings.machining.is_none() {
            // (the machine is most likely the same as last time, the material what the body is of)
            let kept = crate::prefs::get("machine");
            let mut job = Job {
                cutting: kept
                    .and_then(|v| serde_json::from_value(v).ok())
                    .unwrap_or_default(),
                ..Job::default()
            };
            let seen = self.bodies.iter().find(|b| b.visible);
            let of = seen.and_then(|b| Cutting::guess(1000.0 * b.density));
            job.cutting.material = of.map_or(String::new(), |m| m.key.into());
            job.setups
                .push(Setup::new(tr("Top").to_string(), SIDES[0].1, 0));
            self.settings.machining = Some(job);
        }
        self.jobs.drawn = None;
        self.upload_pending = true;
    }

    /// For screenshots: the operations suggested and worked out, and what `name` asks for shown.
    pub(super) fn job_demo(&mut self, name: &str) {
        self.settings.machining = None;
        self.tools.tools = Some(crate::tooling::default_library());
        self.open_jobs();
        let turned = name.starts_with("job-round") || name.starts_with("job-lean");
        if let (true, Some(b)) = (turned, self.bodies.last()) {
            let part = self.cache.get(b.id).and_then(|c| c.part.clone());
            let job =
                part.map(|p| crate::job_lean::example(name.starts_with("job-lean"), b.id, &p));
            self.settings.machining = job;
            self.job_work(false);
            self.jobs.op = name.ends_with("-op").then_some(1);
        } else {
            // ("job-speeds": of a known material, on a small machine)
            let speeds = name == "job-speeds";
            if let (true, Some(job)) = (speeds, &mut self.settings.machining) {
                job.cutting = Cutting {
                    material: "stainless".into(),
                    rpm: 10_000.0,
                    feed: 5000.0,
                    power: 1.5,
                    ..Cutting::default()
                };
            }
            self.job_do(Do::Suggest);
            self.jobs.op = speeds.then_some(1);
            // ("job-probe": its zero found by a probe first)
            if let (true, [.., what]) = (name == "job-probe", crate::job::usual()) {
                self.job_do(Do::AddOp(what));
                self.job_work(false);
            }
        }
        self.jobs.setup = usize::from(name == "job-under");
        self.jobs.show.compare = name.ends_with("-part");
        if name.ends_with("-play") {
            self.job_do(Do::Play);
            self.jobs.playing = false;
            if let Some(p) = &mut self.jobs.player {
                p.go(if turned { 0.7 } else { 0.4 } * p.total);
            }
        }
        self.jobs.drawn = None;
    }

    fn job_library(&mut self) -> Vec<ToolDef> {
        if let Some(t) = &self.tools.tools {
            return t.clone();
        }
        self.jobs.library.get_or_insert_with(load_library).clone()
    }

    /// The job as worked out, if it still is the same one.
    pub(super) fn job_planned(&self) -> Option<Arc<Planned>> {
        let made = self.jobs.outcome.as_ref().filter(|_| self.job_fresh());
        made.map(|o| o.planned.clone())
    }

    /// Whether what was worked out is still of the job and the bodies as they are.
    fn job_fresh(&self) -> bool {
        self.jobs.outcome.as_ref().is_some_and(|o| {
            let ids: Vec<u64> = o.bodies.iter().map(|b| b.0).collect();
            let same = |j: &Job| *j == o.job || j.but_cutting() == o.job.but_cutting();
            self.settings.machining.as_ref().is_some_and(same) && self.state_of(&ids) == o.bodies
        })
    }

    /// The bodies the job reads, brought up to date.
    fn job_input(&mut self) -> Result<Input, String> {
        refresh_cache(&self.bodies, &mut self.cache);
        let job = self.settings.machining.clone().unwrap_or_default();
        Input::of(&job, &self.bodies, &self.cache)
    }

    /// The toolpaths worked out in the background; `settle` leaves out the operations that turn
    /// out to cut nothing.
    pub(super) fn job_work(&mut self, settle: bool) {
        self.when_built(move |app: &mut Self| app.job_work_built(settle));
    }

    fn job_work_built(&mut self, settle: bool) {
        let Some(job) = self.settings.machining.clone() else {
            return;
        };
        let input = match self.job_input() {
            Ok(i) => i,
            Err(e) => {
                self.status = tf!("Machining job: {}", tr_said(&e));
                return;
            }
        };
        let limits = self.gview.limits.clone();
        let ids = input.ids();
        let bodies = self.state_of(&ids);
        self.run_task(tr("Machining job").into(), &ids, move || {
            let mut now = job.clone();
            let mut planned = job::plan(&now, &input, &limits);
            if let (true, Ok(p)) = (settle, &mut planned) {
                job::prune(&mut now, p, &limits);
            }
            Box::new(move |app: &mut Self| app.job_take(&job, now, bodies, planned))
        });
    }

    fn job_take(
        &mut self,
        asked: &Job,
        job: Job,
        bodies: Vec<(u64, u64)>,
        planned: Result<Planned, String>,
    ) {
        if self.settings.machining.as_ref() != Some(asked) {
            self.status = tr("Machining job: changed meanwhile, work it out again").into();
            return;
        }
        match planned {
            Ok(p) => {
                let made = p.setups.iter().flat_map(|s| &s.ops);
                let (mut good, mut bad) = (0, 0);
                for o in made {
                    match &o.made {
                        Ok(m) if m.troubles().is_empty() => good += 1,
                        Err(e) if job::idle(e) => {}
                        _ => bad += 1,
                    }
                }
                let time = super::gview::duration(p.seconds);
                self.status = if bad == 0 {
                    tf!("Machining job: {} operations, {}", good, time)
                } else {
                    tf!(
                        "Machining job: {} operations, {}; {} of them need a look",
                        good + bad,
                        time,
                        bad
                    )
                };
                self.settings.machining = Some(job.clone());
                self.jobs.outcome = Some(Outcome {
                    job,
                    bodies,
                    planned: Arc::new(p),
                });
            }
            Err(e) => {
                self.jobs.outcome = None;
                self.status = tf!("Machining job: {}", tr_said(&e));
            }
        }
        (self.jobs.player, self.jobs.playing, self.jobs.drawn) = (None, false, None);
        self.upload_pending = true;
    }

    fn job_do(&mut self, what: Do) {
        let library = self.job_library();
        let picked = self.picked_bodies();
        let Some(mut job) = self.settings.machining.clone() else {
            return;
        };
        let at = self.jobs.setup;
        match what {
            Do::Work => return self.job_work(false),
            Do::Save => return self.job_save(),
            Do::Sheet => return self.job_sheet(),
            Do::Play => return self.job_play(),
            Do::Close => {
                self.jobs.open = false;
                (self.jobs.player, self.jobs.playing) = (None, false);
                self.jobs.drawn = None;
                self.upload_pending = true;
                return;
            }
            Do::Suggest | Do::Drills => {
                let input = match self.job_input() {
                    Ok(i) => i,
                    Err(e) => {
                        self.status = tf!("Machining job: {}", tr_said(&e));
                        return;
                    }
                };
                let made = match what {
                    Do::Suggest => job::suggest(&mut job, &input, &library),
                    _ => Ok(job::drill_ops(&mut job, at, &input, &library)),
                };
                match made {
                    Ok(0) => {
                        self.status = tr("Machining job: nothing to add").into();
                        return;
                    }
                    Ok(n) => self.status = tf!("Machining job: {} operations added", n),
                    Err(e) => {
                        self.status = tf!("Machining job: {}", tr_said(&e));
                        return;
                    }
                }
                self.settings.machining = Some(job);
                if matches!(what, Do::Suggest) {
                    self.job_work(true);
                }
                return;
            }
            Do::Say(said) => {
                self.status = said;
                return;
            }
            Do::Speeds => {
                let (n, wrong) = set_all(&mut job);
                self.status = match wrong.first() {
                    None => tf!("Machining job: {} operations run by the material", n),
                    Some(w) => tf!("Machining job: {}", tr_said(w)),
                };
            }
            Do::AddSetup(toward, name) => {
                let offset = (job.setups.len() as u32).min(5);
                job.setups.push(Setup::new(name, toward, offset));
                (self.jobs.setup, self.jobs.op) = (job.setups.len() - 1, None);
            }
            Do::DropSetup(k) => {
                job.setups.remove(k);
                (self.jobs.setup, self.jobs.op) = (k.saturating_sub(1), None);
            }
            Do::MoveSetup(k, up) => {
                let to = if up { k.wrapping_sub(1) } else { k + 1 };
                if to < job.setups.len() {
                    job.setups.swap(k, to);
                    self.jobs.setup = to;
                }
            }
            Do::AddOp(what) => {
                let fits = |t: &&ToolDef| what.takes(t);
                let found = job.tools.iter().chain(&library).find(fits).cloned();
                let measures = matches!(what, What::Measure { .. });
                let tool = found.unwrap_or_else(|| match measures {
                    true => crate::tooling::probe(10),
                    false => ToolDef::default(),
                });
                let number = job.with_tool(&tool);
                let tool = ToolDef { number, ..tool };
                if let Some(s) = job.setups.get_mut(at) {
                    // (the zero is found before anything is cut)
                    let to = if measures { 0 } else { s.ops.len() };
                    s.ops.insert(to, Op::new(what, &tool));
                    self.jobs.op = Some(to);
                }
            }
            Do::DropOp(k) => {
                if let Some(s) = job.setups.get_mut(at) {
                    s.ops.remove(k);
                }
                self.jobs.op = None;
                job.drop_unused_tools();
            }
            Do::MoveOp(k, up) => {
                let to = if up { k.wrapping_sub(1) } else { k + 1 };
                if let Some(s) = job.setups.get_mut(at) {
                    if to < s.ops.len() {
                        s.ops.swap(k, to);
                        self.jobs.op = Some(to);
                    }
                }
            }
            Do::Parts(all) => job.parts = if all { Vec::new() } else { picked },
            Do::Holding(none) => job.holding = if none { Vec::new() } else { picked },
            Do::BlankBody => match picked.first() {
                Some(&id) => job.blank = BlankShape::Body { id },
                None => self.status = tr("Select a body first").into(),
            },
            Do::PickSide => match self.picked_normal() {
                Some(n) => {
                    if let Some(s) = job.setups.get_mut(at) {
                        *s = Setup {
                            x: Setup::new(String::new(), n, 0).x,
                            toward: n,
                            ..s.clone()
                        };
                    }
                }
                None => self.status = tr("Pick a flat face first (Select faces)").into(),
            },
            Do::PickFaces(clear) => {
                let face = self.selected_face.and_then(|(id, f)| {
                    let part = self.cache.get(id)?.part.clone()?;
                    FacePick::of(id, &part, f)
                });
                let op = (self.jobs.op).and_then(|k| job.setups.get_mut(at)?.ops.get_mut(k));
                let faces = op.and_then(|o| match &mut o.what {
                    What::Surface { faces, .. }
                    | What::Follow { faces, .. }
                    | What::Side { faces, .. }
                    | What::Measure { faces, .. } => Some(faces),
                    _ => None,
                });
                if let Some(faces) = faces {
                    match (clear, face) {
                        (true, _) => faces.clear(),
                        (_, Some(f)) => match faces.iter().position(|x| *x == f) {
                            Some(k) => {
                                faces.remove(k);
                            }
                            None => faces.push(f),
                        },
                        _ => self.status = tr("Pick a face first (Select faces)").into(),
                    }
                }
            }
        }
        self.settings.machining = Some(job);
        self.jobs.drawn = None;
        self.upload_pending = true;
    }

    /// The way the picked flat face looks, in the world.
    fn picked_normal(&self) -> Option<[f64; 3]> {
        let (id, f) = self.selected_face?;
        let b = self.bodies.iter().find(|b| b.id == id)?;
        let part = self.cache.get(id)?.part.clone()?;
        let p = crate::model::PlaneRef::of(&part, f)?;
        let [x, y, z] = p.normal;
        let n = b.world_xform().dir(nurbix_nurbs::Vec3::new(x, y, z));
        let n = n / n.length();
        // (no noise in what is written to the file)
        Some([n.x, n.y, n.z].map(|v| (v * 1e12).round() / 1e12))
    }

    /// The G-code of the job worked out, one file or one for each setup.
    fn job_save(&mut self) {
        let (Some(job), true) = (self.settings.machining.clone(), self.job_fresh()) else {
            self.status = tr("Machining job: work it out first").into();
            return;
        };
        let Some(planned) = self.jobs.outcome.as_ref().map(|o| o.planned.clone()) else {
            return;
        };
        let style = match job.output.post() {
            Ok(p) => p.style(),
            Err(e) => {
                self.status = tf!("Machining job: {}", tr_said(&e));
                return;
            }
        };
        let Some(path) = super::cam::gcode_dialog("job", &style.extension) else {
            return;
        };
        self.status = match job::write_files(&job, &planned, &path) {
            Ok(said) => said.join("; "),
            Err(e) => tf!("Machining job: {}", tr_said(&e)),
        };
    }

    /// The operator's sheet, as a page.
    fn job_sheet(&mut self) {
        let Some(o) = self.jobs.outcome.as_ref().filter(|_| self.job_fresh()) else {
            return;
        };
        let name = tr("Setup sheet").to_string();
        let file = rfd::FileDialog::new()
            .add_filter("HTML", &["html"])
            .set_file_name(format!("{name}.html"));
        let Some(path) = file.save_file() else { return };
        let title = (self.path.as_ref().and_then(|p| p.file_stem()))
            .map_or(name.clone(), |s| format!("{name}: {}", s.to_string_lossy()));
        let page = job::sheet(&o.job, &o.planned, &title);
        self.status = match std::fs::write(&path, page) {
            Ok(()) => tf!("Saved {}", path.display()),
            Err(e) => tf!("Not saved: {}", e),
        };
    }

    fn job_play(&mut self) {
        if let Some(p) = &self.jobs.player {
            let done = p.at >= p.total;
            self.jobs.playing = !self.jobs.playing || done;
            if done {
                if let Some(p) = &mut self.jobs.player {
                    p.go(0.0);
                }
            }
            return;
        }
        let Some(o) = &self.jobs.outcome else { return };
        let k = o
            .planned
            .setups
            .iter()
            .position(|s| s.index == self.jobs.setup);
        let limits = self.gview.limits.clone();
        self.jobs.player = k.and_then(|k| Player::new(&o.job, &o.planned, k, 60_000, &limits));
        self.jobs.playing = self.jobs.player.is_some();
        (self.jobs.show.material, self.jobs.show.compare) = (true, false);
        self.jobs.drawn = None;
        self.upload_pending = true;
    }

    /// The player moved on, and what is drawn of the job brought up to date.
    pub(super) fn job_tick(&mut self, ctx: &egui::Context) {
        if !self.jobs.open {
            return;
        }
        if self.jobs.playing {
            if let Some(p) = &mut self.jobs.player {
                let dt = ctx.input(|i| i.stable_dt).min(0.1) as f64;
                p.go(p.at + dt * self.jobs.speed);
                self.jobs.playing = p.at < p.total;
                self.jobs.drawn = None;
                ctx.request_repaint();
            }
        }
        let key = (self.jobs.setup, self.jobs.op, self.jobs.show);
        if self.jobs.drawn == Some(key) {
            return;
        }
        self.jobs.drawn = Some(key);
        (self.jobs.solid, self.jobs.lines) = (None, Vec::new());
        self.upload_pending = true;
        let Some(o) = &self.jobs.outcome else { return };
        let planned = o.planned.clone();
        let Some(k) = planned
            .setups
            .iter()
            .position(|s| s.index == self.jobs.setup)
        else {
            return;
        };
        let s = &planned.setups[k];
        // the operation picked, by its place among those worked out
        let op = (self.jobs.op).and_then(|o| s.ops.iter().position(|p| p.index == o));
        if self.jobs.show.material {
            self.jobs.solid = Some(match &self.jobs.player {
                Some(p) => p.solid(),
                None => {
                    let k = op.map_or(s.ops.len(), |k| k + 1);
                    match s.carved(k) {
                        // (a tool that leaned: the material as it is from every side)
                        Some(c) => shape(
                            &c.coarser(1_500_000),
                            &s.side,
                            (self.jobs.show.compare).then_some(&*s.part),
                        ),
                        None => {
                            let now = s.after(k);
                            let top = coarse(now, 250_000);
                            let below = s.under.as_ref().map(|u| coarse(u, 250_000));
                            let part =
                                (self.jobs.show.compare).then(|| top.tops(&s.part, top.bottom));
                            let tol = 0.05_f64.max(1.5 * now.blur);
                            solid(
                                &top,
                                below.as_ref(),
                                &s.side,
                                part.as_ref().map(|p| (&p[..], tol)),
                            )
                        }
                    }
                }
            });
        }
        if self.jobs.show.paths && !self.jobs.playing {
            self.jobs.lines = paths(&planned, k, op, 400_000);
        }
        let size = s
            .part
            .bounds()
            .map_or(20.0, |(lo, hi)| 0.3 * (hi - lo).length());
        self.jobs.lines.extend(axes(&s.side, size));
    }

    /// What of the job goes into the scene, and whether the bodies are drawn too.
    pub(super) fn job_drawn(&self) -> Option<(Option<&Solid>, &[LineVertex], bool)> {
        self.jobs.open.then(|| {
            let solid = self.jobs.solid.as_ref();
            let part = self.jobs.show.part || solid.is_none();
            (solid, &self.jobs.lines[..], part)
        })
    }

    /// The bodies whose place the material takes in the view: the parts and the blank.
    pub(super) fn job_parts(&self) -> Vec<u64> {
        let Some(job) = &self.settings.machining else {
            return Vec::new();
        };
        let all = job.parts.is_empty();
        let blank = match job.blank {
            BlankShape::Body { id } => Some(id),
            _ => None,
        };
        (self.bodies.iter().map(|b| b.id))
            .filter(|id| {
                Some(*id) == blank || job.parts.contains(id) || all && !job.holding.contains(id)
            })
            .collect()
    }

    pub(super) fn job_ui(&mut self, ctx: &egui::Context) {
        if !self.jobs.open {
            return;
        }
        if self.settings.machining.is_none() {
            // (the project was changed for another one)
            self.jobs.open = false;
            return;
        }
        let library = self.job_library();
        let fresh = self.job_fresh();
        let Some(mut job) = self.settings.machining.clone() else {
            return;
        };
        let before = job.clone();
        let names = |ids: &[u64]| -> String {
            let n = ids
                .iter()
                .filter_map(|id| self.bodies.iter().find(|b| b.id == *id));
            n.map(|b| b.name.clone()).collect::<Vec<_>>().join(", ")
        };
        let (parts, holding) = (names(&job.parts), names(&job.holding));
        let blank_body = match job.blank {
            BlankShape::Body { id } => names(&[id]),
            _ => String::new(),
        };
        let mut ask: Vec<Do> = Vec::new();
        let outcome = self.jobs.outcome.as_ref().map(|o| o.planned.clone());
        let state = &mut self.jobs;
        state.setup = state.setup.min(job.setups.len().saturating_sub(1));
        crate::ui::task_window(tr("Machining job")).show(ctx, |ui| {
            stock_ui(ui, &mut job, (&parts, &holding, &blank_body), &mut ask);
            ui.separator();
            setups_ui(ui, &mut job, state, outcome.as_deref().filter(|_| fresh), &mut ask);
            let at = state.setup;
            if let Some(op) = state.op {
                op_ui(ui, &mut job, (at, op), &library, &mut ask);
            }
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                let some = job.setups.iter().any(|s| s.ops.iter().any(|o| o.on));
                if ui
                    .add_enabled(some, egui::Button::new(tr("Work out")))
                    .on_hover_text(tr("Toolpaths of every operation, each out of the material the ones before it left, checked against the part, the holder and what holds the work"))
                    .clicked()
                {
                    ask.push(Do::Work);
                }
                let empty = job.setups.iter().any(|s| s.ops.is_empty()) || job.setups.is_empty();
                if ui
                    .add_enabled(empty, egui::Button::new(tr("Suggest operations")))
                    .on_hover_text(tr("Fills the setups that have no operations with tools of the library: facing, roughing, walls and floors, slopes, holes; what cuts nothing is left out"))
                    .clicked()
                {
                    ask.push(Do::Suggest);
                }
                if ui
                    .add_enabled(some && job.cutting.material().is_some(), egui::Button::new(tr("Speeds by the material")))
                    .on_hover_text(tr("Spindle and feeds of every operation as the material, its tool and the machine ask for them, and passes no deeper than suits the tool"))
                    .on_disabled_hover_text(tr("Say under Work what the part is made of"))
                    .clicked()
                {
                    ask.push(Do::Speeds);
                }
            });
            match (&outcome, fresh) {
                (Some(p), true) => outcome_ui(ui, &job, p, state, &mut ask),
                (Some(_), false) => {
                    ui.weak(tr("Changed since it was worked out."));
                }
                _ => {}
            }
            ui.separator();
            output_ui(ui, &mut job);
            ui.horizontal_wrapped(|ui| {
                if ui
                    .add_enabled(fresh, egui::Button::new(tr("Save G-code…")))
                    .clicked()
                {
                    ask.push(Do::Save);
                }
                if ui
                    .add_enabled(fresh, egui::Button::new(tr("Setup sheet…")))
                    .on_hover_text(tr("A page for the machine's operator: tools, zeros, operations and times"))
                    .clicked()
                {
                    ask.push(Do::Sheet);
                }
                if ui.button(tr("Close")).clicked() {
                    ask.push(Do::Close);
                }
            });
        });
        if job != before {
            if job.cutting.limits() != before.cutting.limits() {
                // (kept for the next job, without what this one is made of)
                let machine = Cutting {
                    material: String::new(),
                    pace: String::new(),
                    ..job.cutting.clone()
                };
                if let Ok(v) = serde_json::to_value(machine) {
                    crate::prefs::set("machine", v);
                }
            }
            self.settings.machining = Some(job);
            self.dirty = true;
        }
        for a in ask {
            self.job_do(a);
        }
    }
}

/// The parts, the blank and what holds the work.
fn stock_ui(ui: &mut egui::Ui, job: &mut Job, names: (&str, &str, &str), ask: &mut Vec<Do>) {
    if !crate::ui::section(ui, tr("Work")) {
        return;
    }
    let (parts, holding, blank) = names;
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Parts"));
        ui.strong(match parts {
            "" => tr("every visible body"),
            p => p,
        });
        if ui.small_button(tr("The selected ones")).clicked() {
            ask.push(Do::Parts(false));
        }
        if !job.parts.is_empty() && ui.small_button(tr("All")).clicked() {
            ask.push(Do::Parts(true));
        }
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Held by")).on_hover_text(tr(
            "Vice jaws, clamps: the tool and its holder keep off them",
        ));
        ui.strong(match holding {
            "" => tr("nothing"),
            p => p,
        });
        if ui.small_button(tr("The selected ones")).clicked() {
            ask.push(Do::Holding(false));
        }
        if !job.holding.is_empty() && ui.small_button(tr("None")).clicked() {
            ask.push(Do::Holding(true));
        }
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Blank"));
        let block = matches!(job.blank, BlankShape::Block { .. });
        if ui.radio(block, tr("Block")).clicked() && !block {
            job.blank = BlankShape::default();
        }
        let bar = matches!(job.blank, BlankShape::Bar { .. });
        if ui.radio(bar, tr("Round bar")).clicked() && !bar {
            job.blank = BlankShape::Bar {
                along: 2,
                more: 1.0,
                ends: 1.0,
            };
        }
        let body = matches!(job.blank, BlankShape::Body { .. });
        if ui
            .radio(body, tr("The selected body"))
            .on_hover_text(tr("A casting or a sawn piece drawn in the project"))
            .clicked()
        {
            ask.push(Do::BlankBody);
        }
    });
    egui::Grid::new("job_blank").num_columns(2).show(ui, |ui| {
        let wide = [0.0, 1000.0];
        match &mut job.blank {
            BlankShape::Block { sides, over, under } => {
                value(ui, tr("More at the sides (mm)"), sides, 0.05, wide);
                value(ui, tr("More on top (mm)"), over, 0.05, wide);
                value(ui, tr("More below (mm)"), under, 0.05, wide);
            }
            BlankShape::Bar { along, more, ends } => {
                crate::ui::named(ui, tr("Along"));
                ui.horizontal_wrapped(|ui| {
                    for (k, n) in ["X", "Y", "Z"].iter().enumerate() {
                        ui.selectable_value(along, k as u8, *n);
                    }
                });
                ui.end_row();
                value(ui, tr("More all round (mm)"), more, 0.05, wide);
                value(ui, tr("More at each end (mm)"), ends, 0.05, wide);
            }
            BlankShape::Body { .. } => {
                crate::ui::named(ui, tr("Body"));
                ui.strong(blank);
                ui.end_row();
            }
        }
    });
    egui::Grid::new("job_material")
        .num_columns(2)
        .show(ui, |ui| {
            material_rows(ui, "job_stuff", &mut job.cutting);
        });
}

/// The setups and the operations of the picked one.
fn setups_ui(
    ui: &mut egui::Ui,
    job: &mut Job,
    state: &mut JobState,
    planned: Option<&Planned>,
    ask: &mut Vec<Do>,
) {
    if !crate::ui::section(ui, tr("Setups")) {
        return;
    }
    let several = job.setups.len();
    ui.horizontal_wrapped(|ui| {
        for (k, s) in job.setups.iter().enumerate() {
            let text = format!("{} {}", k + 1, s.name);
            if ui.selectable_label(state.setup == k, text).clicked() && state.setup != k {
                (state.setup, state.op) = (k, None);
                (state.player, state.playing) = (None, false);
            }
        }
        ui.menu_button(tr("+ Setup"), |ui| {
            for (name, toward) in SIDES {
                if ui.button(tr(name)).clicked() {
                    ask.push(Do::AddSetup(toward, tr(name).to_string()));
                    ui.close();
                }
            }
        });
    });
    let k = state.setup;
    let tools = job.tools.clone();
    let hand = job.turning == Turning::Hand;
    let Some(s) = job.setups.get_mut(k) else {
        return;
    };
    egui::Grid::new("job_setup").num_columns(2).show(ui, |ui| {
        crate::ui::named(ui, tr("Name"));
        ui.text_edit_singleline(&mut s.name);
        ui.end_row();
        crate::ui::named(ui, tr("Tool from"));
        crate::ui::list(ui, "job_side", 170.0)
            .selected_text(side_name(s.toward))
            .show_ui(ui, |ui| {
                for (name, toward) in SIDES {
                    if ui.selectable_label(s.toward == toward, tr(name)).clicked() {
                        *s = Setup {
                            x: Setup::new(String::new(), toward, 0).x,
                            toward,
                            ..s.clone()
                        };
                    }
                }
                if ui
                    .selectable_label(false, tr("The picked face"))
                    .on_hover_text(tr("Square to the flat face picked in the view"))
                    .clicked()
                {
                    ask.push(Do::PickSide);
                }
            });
        ui.end_row();
        ui.label(tr("Zero"));
        let zeros = [
            (Zero::BlankTop, tr("Middle of the blank's top")),
            (Zero::BlankCorner, tr("Corner of the blank")),
            (Zero::PartTop, tr("Middle of the part's top")),
            (Zero::PartCorner, tr("Corner of the part")),
        ];
        let point = matches!(s.zero, Zero::Point { .. });
        crate::ui::list(ui, "job_zero", 170.0)
            .selected_text(
                (zeros.iter().find(|(z, _)| *z == s.zero)).map_or(tr("A point"), |(_, n)| n),
            )
            .show_ui(ui, |ui| {
                for (z, n) in zeros {
                    ui.selectable_value(&mut s.zero, z, n);
                }
                if ui.selectable_label(point, tr("A point")).clicked() && !point {
                    s.zero = Zero::Point { p: [0.0; 3] };
                }
            });
        ui.end_row();
        if let Zero::Point { p } = &mut s.zero {
            ui.label(tr("At (x, y, z)"));
            ui.horizontal(|ui| {
                for v in p {
                    ui.add(egui::DragValue::new(v).speed(0.1));
                }
            });
            ui.end_row();
        }
        if hand {
            ui.label(tr("Work offset"));
            crate::ui::list(ui, "job_offset", 90.0)
                .selected_text(format!("G{}", 54 + s.offset))
                .show_ui(ui, |ui| {
                    for o in 0..6 {
                        ui.selectable_value(&mut s.offset, o, format!("G{}", 54 + o));
                    }
                });
            ui.end_row();
        }
    });
    let done = planned.and_then(|p| p.setups.iter().find(|x| x.index == k));
    let red = Color32::from_rgb(230, 80, 60);
    for (i, op) in s.ops.iter_mut().enumerate() {
        let worked = done.and_then(|d| d.ops.iter().position(|o| o.index == i).map(|n| (d, n)));
        ui.horizontal(|ui| {
            ui.checkbox(&mut op.on, "");
            if let Some((_, n)) = worked {
                let c = tone(n).map(|v| (v * 255.0) as u8);
                ui.colored_label(Color32::from_rgb(c[0], c[1], c[2]), "■");
            }
            let mut text = RichText::new(format!("{} {}", i + 1, op.told(&tools)));
            if !op.on {
                text = text.weak();
            }
            let bad = worked.is_some_and(|(d, n)| match &d.ops[n].made {
                Ok(m) => !m.troubles().is_empty(),
                Err(e) => !job::idle(e),
            });
            if bad {
                text = text.color(red);
            }
            let label = egui::Button::selectable(state.op == Some(i), text).truncate();
            if ui.add(label).clicked() {
                state.op = (state.op != Some(i)).then_some(i);
                // the player goes to where the operation begins
                let begins = worked.zip(state.player.as_ref());
                match begins.and_then(|((_, n), p)| p.begins(n)) {
                    Some(t) => state.player.iter_mut().for_each(|p| p.go(t)),
                    None => (state.player, state.playing) = (None, false),
                }
                state.drawn = None;
            }
        });
        let Some((d, n)) = worked else { continue };
        match &d.ops[n].made {
            Err(e) if job::idle(e) => {
                ui.weak(tr_said(e));
            }
            Err(e) => {
                ui.colored_label(red, tr_said(e));
            }
            Ok(m) => {
                for t in m.troubles() {
                    ui.add(egui::Label::new(RichText::new(t).color(red)).wrap());
                }
                for t in &m.notes {
                    ui.add(egui::Label::new(RichText::new(t).weak()).wrap());
                }
                if state.op == Some(i) {
                    let time = super::gview::duration(m.time.total);
                    ui.weak(match op.what {
                        What::Measure { .. } => time,
                        _ => tf!("{}, removes {} mm³", time, m.report.removed.round()),
                    });
                }
            }
        }
    }
    ui.horizontal_wrapped(|ui| {
        ui.menu_button(tr("+ Operation"), |ui| {
            let (leaning, plain): (Vec<What>, Vec<What>) =
                (job::usual().into_iter()).partition(crate::job_lean::leans);
            for w in plain {
                if ui.button(tr(w.label())).clicked() {
                    ask.push(Do::AddOp(w));
                    ui.close();
                }
            }
            if ui
                .button(tr("Drilling, a drill for each size"))
                .on_hover_text(tr(
                    "An operation for each size of the round holes open to this side",
                ))
                .clicked()
            {
                ask.push(Do::Drills);
                ui.close();
            }
            ui.separator();
            ui.weak(tr("With rotary axes"));
            for w in leaning {
                if ui.button(tr(w.label())).clicked() {
                    ask.push(Do::AddOp(w));
                    ui.close();
                }
            }
        });
        if let Some(i) = state.op {
            if ui.small_button("▲").on_hover_text(tr("earlier")).clicked() {
                ask.push(Do::MoveOp(i, true));
            }
            if ui.small_button("▼").on_hover_text(tr("later")).clicked() {
                ask.push(Do::MoveOp(i, false));
            }
            if ui
                .small_button("×")
                .on_hover_text(tr("remove the operation"))
                .clicked()
            {
                ask.push(Do::DropOp(i));
            }
        } else if several > 1 {
            if ui
                .small_button("▲")
                .on_hover_text(tr("this setup earlier"))
                .clicked()
            {
                ask.push(Do::MoveSetup(k, true));
            }
            if ui
                .small_button("▼")
                .on_hover_text(tr("this setup later"))
                .clicked()
            {
                ask.push(Do::MoveSetup(k, false));
            }
            if ui
                .small_button("×")
                .on_hover_text(tr("remove the setup"))
                .clicked()
            {
                ask.push(Do::DropSetup(k));
            }
        }
    });
}

/// The fields of the picked operation and of its tool.
fn op_ui(
    ui: &mut egui::Ui,
    job: &mut Job,
    (setup, k): (usize, usize),
    library: &[ToolDef],
    ask: &mut Vec<Do>,
) {
    if crate::ui::section(ui, tr("Operation")) {
        fields(ui, job, (setup, k), library, false, ask);
    }
}

/// The fields of a driven tool's operation on a lathe: of the only one of `job`, a milling job
/// made up for it. What there is to say of it.
pub(super) fn driven_ui(ui: &mut egui::Ui, job: &mut Job, library: &[ToolDef]) -> Option<String> {
    let mut ask = Vec::new();
    fields(ui, job, (0, 0), library, true, &mut ask);
    ask.into_iter().find_map(|a| match a {
        Do::Say(s) => Some(s),
        _ => None,
    })
}

fn fields(
    ui: &mut egui::Ui,
    job: &mut Job,
    (setup, k): (usize, usize),
    library: &[ToolDef],
    driven: bool,
    ask: &mut Vec<Do>,
) {
    let Some(mut op) = job.setups.get(setup).and_then(|s| s.ops.get(k)).cloned() else {
        return;
    };
    egui::Grid::new("job_op").num_columns(2).show(ui, |ui| {
        crate::ui::named(ui, tr("Name"));
        ui.add(egui::TextEdit::singleline(&mut op.name).hint_text(tr(op.what.label())));
        ui.end_row();
        crate::ui::named(ui, tr("Tool"));
        let own = job.tools.iter().find(|t| t.number == op.tool).cloned();
        let shown = own.as_ref().map_or_else(|| "?".into(), ToolDef::told);
        crate::ui::list(ui, "job_tool", 170.0)
            .selected_text(shown)
            .show_ui(ui, |ui| {
                let mut chosen = None;
                for t in job.tools.iter().filter(|t| op.what.takes(t)) {
                    if ui.selectable_label(t.number == op.tool, t.told()).clicked() {
                        chosen = Some(t.clone());
                    }
                }
                let known = |t: &ToolDef| job.tools.contains(t);
                for t in library.iter().filter(|t| op.what.takes(t) && !known(t)) {
                    let text = tf!("{}, from the library", t.told());
                    if ui.selectable_label(false, text).clicked() {
                        chosen = Some(t.clone());
                    }
                }
                if let Some(t) = chosen {
                    let number = job.with_tool(&t);
                    op.take(&ToolDef { number, ..t });
                }
            });
        ui.end_row();
        let probes = matches!(op.what, What::Measure { .. });
        let (feed, plunge) = match probes {
            true => (tr("First touch (mm/min)"), tr("Second touch (mm/min)")),
            false => (tr("Feed (mm/min)"), tr("Plunge feed (mm/min)")),
        };
        value(ui, feed, &mut op.feed, 5.0, [1.0, 1e5]);
        value(ui, plunge, &mut op.plunge, 5.0, [1.0, 1e5]);
        if !probes {
            value(ui, tr("Spindle (rpm)"), &mut op.spindle, 50.0, [0.0, 1e5]);
            ui.label("");
            ui.vertical(|ui| {
                let mut said = None;
                op_speeds(ui, job, &mut op, &mut said);
                ask.extend(said.map(Do::Say));
            });
            ui.end_row();
        }
        what_ui(ui, &mut op.what, driven, ask);
        if !crate::job_lean::leans(&op.what) && !probes {
            let mut bottom = matches!(op.depth, Depth::Bottom { .. });
            let was = bottom;
            let of = [
                (true, tr("the part's bottom"), ""),
                (false, tr("a depth"), ""),
            ];
            choose(ui, (tr("Down to"), ""), &mut bottom, &of);
            if bottom != was {
                op.depth = match bottom {
                    true => Depth::default(),
                    false => Depth::Under { top: 5.0 },
                };
            }
            match &mut op.depth {
                Depth::Bottom { past } => {
                    value(ui, tr("Past it (mm)"), past, 0.05, [0.0, 100.0]);
                }
                Depth::Under { top } => {
                    value(ui, tr("Below the part's top (mm)"), top, 0.1, [-1e4, 1e4]);
                }
            }
        }
        value(
            ui,
            tr("Clearance (mm)"),
            &mut op.clearance,
            0.5,
            [0.1, 500.0],
        );
    });
    if let Some(t) = job.tools.iter_mut().find(|t| t.number == op.tool) {
        ui.label(RichText::new(tr("Tool")).strong());
        egui::Grid::new("job_tool_is")
            .num_columns(2)
            .show(ui, |ui| {
                crate::ui::named(ui, tr("Number"));
                // (its operations follow it)
                ui.label(format!("T{}", t.number));
                ui.end_row();
                let probe = t.kind == ToolKind::Probe;
                if probe {
                    let ball = tr("Ball diameter (mm)");
                    value(ui, ball, &mut t.diameter, 0.05, [0.3, 30.0]);
                } else {
                    edge_rows(ui, "job_edge", t);
                    value(ui, tr("Flute length (mm)"), &mut t.flute, 0.5, [0.0, 500.0]);
                }
                value(ui, tr("Sticks out (mm)"), &mut t.reach, 0.5, [0.0, 1000.0]);
                let wide = match probe {
                    true => tr("Body diameter (mm)"),
                    false => tr("Holder diameter (mm)"),
                };
                value(ui, wide, &mut t.holder, 0.5, [0.0, 500.0]);
                if t.kind == ToolKind::Tap {
                    value(ui, tr("Pitch (mm)"), &mut t.pitch, 0.05, [0.05, 20.0]);
                }
            });
        ui.weak(tr("A length of 0 is not known: it is not checked."));
    }
    if let Some(o) = job.setups.get_mut(setup).and_then(|s| s.ops.get_mut(k)) {
        *o = op;
    }
}

/// The fields of what an operation does (rows of a grid); `driven`: on a lathe.
fn what_ui(ui: &mut egui::Ui, what: &mut What, driven: bool, ask: &mut Vec<Do>) {
    let deep = [0.01, 200.0];
    let percent = |ui: &mut egui::Ui, v: &mut f64| {
        let mut pct = 100.0 * *v;
        crate::ui::named(ui, tr("Stepover (% of the diameter)"));
        ui.add(egui::DragValue::new(&mut pct).speed(0.5).range(1.0..=100.0));
        ui.end_row();
        *v = pct / 100.0;
    };
    match what {
        What::Face {
            stepdown,
            stepover,
            leave,
        } => {
            value(ui, tr("Stepdown (mm)"), stepdown, 0.05, deep);
            percent(ui, stepover);
            value(ui, tr("Leave (mm)"), leave, 0.01, [0.0, 50.0]);
        }
        What::Rough {
            stepdown,
            stepover,
            leave,
            adaptive,
            ramp,
        } => {
            value(ui, tr("Stepdown (mm)"), stepdown, 0.05, deep);
            percent(ui, stepover);
            value(ui, tr("Leave (mm)"), leave, 0.01, [0.0, 50.0]);
            value(
                ui,
                tr("Ramp in at (°, 0: straight down)"),
                ramp,
                0.1,
                [0.0, 45.0],
            );
            ui.label("");
            ui.checkbox(adaptive, tr("Even load (adaptive)"));
            ui.end_row();
        }
        What::Walls {
            stepdown,
            stepover,
            walls,
            floors,
        } => {
            value(ui, tr("Stepdown (mm)"), stepdown, 0.05, deep);
            percent(ui, stepover);
            ui.label("");
            ui.vertical(|ui| {
                ui.checkbox(walls, tr("Walls"));
                ui.checkbox(floors, tr("Floors"));
            });
            ui.end_row();
        }
        What::Surface {
            way,
            apart,
            tolerance,
            slope,
            faces,
        } => {
            crate::ui::named(ui, tr("Along"));
            ui.horizontal_wrapped(|ui| {
                ui.selectable_value(way, Way::LinesX, "X");
                ui.selectable_value(way, Way::LinesY, "Y");
                ui.selectable_value(way, Way::Levels, tr("levels"));
            });
            ui.end_row();
            value(ui, tr("Lines apart (mm)"), apart, 0.01, [0.005, 50.0]);
            value(ui, tr("Tolerance (mm)"), tolerance, 0.001, [0.0001, 1.0]);
            crate::ui::named(ui, tr("Slopes from, to (°)"))
                .on_hover_text(tr("0 lies flat, 90 stands upright"));
            ui.horizontal_wrapped(|ui| {
                let [a, b] = slope;
                ui.add(egui::DragValue::new(a).speed(0.5).range(0.0..=*b));
                ui.add(egui::DragValue::new(b).speed(0.5).range(*a..=90.0));
            });
            ui.end_row();
            faces_ui(ui, faces, tr("all"), ask);
        }
        What::Slots { stepdown, ramp } => {
            value(ui, tr("Stepdown (mm)"), stepdown, 0.05, deep);
            value(
                ui,
                tr("Ramp in at (°, 0: straight down)"),
                ramp,
                0.1,
                [0.0, 45.0],
            );
        }
        What::Holes {
            which,
            cycle,
            dwell,
            peck,
            retract,
            past,
            only,
            every,
        } => {
            if !driven {
                ui.label("");
                ui.checkbox(every, tr("From every side"))
                    .on_hover_text(tr("Holes that open to other sides too, the tool turned to each of them by the rotary axes"));
                ui.end_row();
            }
            let kind = |w: &Which| match w {
                Which::Fitting => 0,
                Which::All => 1,
                Which::Between { .. } => 2,
            };
            let mut of = kind(which);
            let all = [
                (0, tr("the tool's size"), ""),
                (1, tr("all"), ""),
                (2, tr("between"), ""),
            ];
            choose(ui, (tr("Holes"), ""), &mut of, &all);
            if of != kind(which) {
                *which = match of {
                    0 => Which::Fitting,
                    1 => Which::All,
                    _ => Which::Between { from: 3.0, to: 8.0 },
                };
            }
            if let Which::Between { from, to } = which {
                crate::ui::named(ui, tr("Diameters from, to (mm)"));
                ui.horizontal_wrapped(|ui| {
                    ui.add(egui::DragValue::new(from).speed(0.05).range(0.0..=1000.0));
                    ui.add(egui::DragValue::new(to).speed(0.05).range(0.0..=1000.0));
                });
                ui.end_row();
            }
            let all = [
                (Pecking::Straight, tr("G81 drill"), ""),
                (Pecking::Dwell, tr("G82 dwell"), ""),
                (Pecking::Peck, tr("G83 peck"), ""),
            ];
            let hint = tr("A tap and a reamer have their own");
            choose(ui, (tr("Cycle"), hint), cycle, &all);
            match cycle {
                Pecking::Dwell => value(ui, tr("Dwell (s)"), dwell, 0.05, [0.0, 60.0]),
                Pecking::Peck => value(ui, tr("Peck depth (mm)"), peck, 0.1, [0.05, 100.0]),
                Pecking::Straight => {}
            }
            value(
                ui,
                tr("Retract above the hole (mm)"),
                retract,
                0.1,
                [0.1, 100.0],
            );
            value(ui, tr("Breakthrough (mm)"), past, 0.1, [0.0, 50.0]);
            value(
                ui,
                tr("Only this deep (mm, 0: all)"),
                only,
                0.1,
                [0.0, 500.0],
            );
        }
        What::Follow {
            along,
            apart,
            tolerance,
            stance,
            lead,
            tilt,
            most,
            faces,
        } => {
            faces_ui(ui, faces, tr("all"), ask);
            let all = [
                (Along::X, "X", ""),
                (Along::Y, "Y", ""),
                (Along::Levels, tr("levels"), ""),
                (Along::U, tr("the face"), tr("Along each face's own lines")),
                (
                    Along::V,
                    tr("across it"),
                    tr("Across each face's own lines"),
                ),
            ];
            choose(ui, (tr("Along"), ""), along, &all);
            value(ui, tr("Lines apart (mm)"), apart, 0.01, [0.005, 50.0]);
            value(ui, tr("Tolerance (mm)"), tolerance, 0.001, [0.0001, 1.0]);
            let all = [
                (
                    Stance::Upright,
                    tr("upright"),
                    tr("As the setup looks; it leans only where it or its holder would touch the work"),
                ),
                (
                    Stance::Square,
                    tr("square to the face"),
                    tr("Turned by the lean below; away from what it would touch"),
                ),
            ];
            choose(ui, (tr("The tool stands"), ""), stance, &all);
            if *stance == Stance::Square {
                value(ui, tr("Leans forward (°)"), lead, 0.1, [-60.0, 60.0]);
                value(ui, tr("Leans to the left (°)"), tilt, 0.1, [-60.0, 60.0]);
            }
            value(
                ui,
                tr("No farther from upright than (°)"),
                most,
                0.5,
                [0.0, 180.0],
            );
        }
        What::Side {
            stepdown,
            leave,
            past,
            tolerance,
            most,
            faces,
        } => {
            faces_ui(ui, faces, tr("none"), ask);
            value(
                ui,
                tr("Stepdown (mm, 0: all at once)"),
                stepdown,
                0.1,
                [0.0, 200.0],
            );
            value(ui, tr("Leave (mm)"), leave, 0.01, [0.0, 50.0]);
            value(
                ui,
                tr("Past the lower edge (mm)"),
                past,
                0.05,
                [-50.0, 50.0],
            );
            value(ui, tr("Tolerance (mm)"), tolerance, 0.001, [0.0001, 1.0]);
            value(
                ui,
                tr("No farther from upright than (°)"),
                most,
                0.5,
                [0.0, 180.0],
            );
        }
        What::Round {
            about,
            rough,
            around,
            stepdown,
            leave,
            apart,
            tolerance,
            core,
            ends,
        } => {
            ui.label(tr("Round the axis")).on_hover_text(tr(
                "Through the place where the rotary axes meet (under Machine)",
            ));
            ui.horizontal_wrapped(|ui| {
                for (k, n) in ["X", "Y", "Z"].iter().enumerate() {
                    ui.selectable_value(about, k as u8, *n);
                }
            });
            ui.end_row();
            let all = [
                (false, tr("along the axis"), ""),
                (true, tr("round it"), ""),
            ];
            choose(ui, (tr("The tool goes"), ""), around, &all);
            if *rough {
                value(ui, tr("Stepdown (mm)"), stepdown, 0.05, deep);
                percent(ui, apart);
                value(ui, tr("Leave (mm)"), leave, 0.01, [0.0, 50.0]);
            } else {
                value(ui, tr("Lines apart (mm)"), apart, 0.01, [0.005, 50.0]);
            }
            value(ui, tr("Tolerance (mm)"), tolerance, 0.001, [0.0001, 1.0]);
            value(
                ui,
                tr("No nearer to the axis than (mm)"),
                core,
                0.1,
                [0.0, 1e4],
            );
            crate::ui::named(ui, tr("Left out at the ends (mm)"));
            ui.horizontal_wrapped(|ui| {
                for v in ends {
                    ui.add(egui::DragValue::new(v).speed(0.1).range(-100.0..=1e4));
                }
            });
            ui.end_row();
        }
        What::Measure {
            x,
            y,
            top,
            faces,
            deep: below,
            within,
            travel,
        } => {
            faces_ui(ui, faces, tr("the blank"), ask);
            if faces.is_empty() {
                for (axis, letter, spot) in [("Along X", 'X', x), ("Along Y", 'Y', y)] {
                    crate::ui::named(ui, tr(axis));
                    let name = |s: Spot| match s {
                        Spot::No => tr("nothing").to_string(),
                        Spot::Low => tf!("the side at {}", format!("−{letter}")),
                        Spot::High => tf!("the side at {}", format!("+{letter}")),
                        Spot::Middle => tr("the middle of both sides").to_string(),
                    };
                    crate::ui::list(ui, &format!("job_spot_{letter}"), 170.0)
                        .selected_text(name(*spot))
                        .show_ui(ui, |ui| {
                            for s in [Spot::No, Spot::Low, Spot::High, Spot::Middle] {
                                ui.selectable_value(spot, s, name(s));
                            }
                        });
                    ui.end_row();
                }
                crate::ui::named(ui, tr("Height"));
                ui.checkbox(top, tr("the top"));
                ui.end_row();
            }
            value(
                ui,
                tr("Sides touched below the top (mm)"),
                below,
                0.1,
                [0.1, 500.0],
            );
            value(
                ui,
                tr("Zero set by hand to within (mm)"),
                within,
                0.1,
                [0.05, 100.0],
            );
            value(ui, tr("Feed in the air (mm/min)"), travel, 10.0, [1.0, 1e5]);
            ui.label("");
            ui.add(
                egui::Label::new(
                    RichText::new(tr(
                        "Set the zero by hand first. The probe's length is measured to the ball's lowest point, and its ball calibrated on the machine.",
                    ))
                    .weak(),
                )
                .wrap(),
            );
            ui.end_row();
        }
    }
}

/// The faces an operation is for; `none` tells what it takes with none picked.
fn faces_ui(ui: &mut egui::Ui, faces: &[FacePick], none: &str, ask: &mut Vec<Do>) {
    crate::ui::named(ui, tr("Faces"));
    ui.horizontal_wrapped(|ui| {
        ui.label(match faces.len() {
            0 => none.to_string(),
            n => n.to_string(),
        });
        if ui
            .small_button(tr("The picked face"))
            .on_hover_text(tr(
                "Adds the face picked in the view, or takes it out again",
            ))
            .clicked()
        {
            ask.push(Do::PickFaces(false));
        }
        if !faces.is_empty() && ui.small_button(tr("Clear")).clicked() {
            ask.push(Do::PickFaces(true));
        }
    });
    ui.end_row();
}

/// What was worked out: the time, what is left, and the player.
fn outcome_ui(ui: &mut egui::Ui, job: &Job, p: &Planned, state: &mut JobState, ask: &mut Vec<Do>) {
    let _ = job;
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Machining time"));
        ui.strong(super::gview::duration(p.seconds));
    });
    if let Some(s) = p.setups.iter().find(|s| s.index == state.setup) {
        let r = &s.left;
        if r.gouges > 0 {
            let red = Color32::from_rgb(230, 80, 60);
            ui.colored_label(
                red,
                tf!(
                    "{:.2} mm² of the part is cut too deep, seen from here",
                    r.gouge_area
                ),
            );
        }
        ui.label(if r.left > 0.0 {
            tf!(
                "Left on the part, seen from here: {} mm³, {} mm at the thickest",
                r.left.round(),
                num((r.thickest * 100.0).round() / 100.0)
            )
        } else {
            tr("Nothing is left on the part, seen from here").to_string()
        });
    }
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Show"));
        ui.checkbox(&mut state.show.part, tr("Part"));
        ui.checkbox(&mut state.show.material, tr("Material"));
        ui.checkbox(&mut state.show.paths, tr("Paths"));
        ui.add_enabled(
            state.player.is_none(),
            egui::Checkbox::new(&mut state.show.compare, tr("Against the part")),
        )
        .on_hover_text(tr("Green: done; yellow: still on it; red: cut too deep"));
    });
    ui.horizontal(|ui| {
        if crate::ui::play_button(ui, false, state.playing)
            .on_hover_text(tr("The setup cut move by move"))
            .clicked()
        {
            ask.push(Do::Play);
        }
        if let Some(p) = &mut state.player {
            let mut t = p.at;
            let slider = egui::Slider::new(&mut t, 0.0..=p.total).show_value(false);
            let moved = ui.add(slider).changed();
            if moved {
                p.go(t);
                state.playing = false;
                state.drawn = None;
            }
            ui.label(super::gview::duration(p.at));
            if ui.small_button("×").on_hover_text(tr("Close")).clicked() {
                (state.player, state.playing, state.drawn) = (None, false, None);
            }
        }
    });
    if state.player.is_some() {
        ui.horizontal(|ui| {
            ui.label(tr("Speed"));
            ui.add(
                egui::Slider::new(&mut state.speed, 1.0..=500.0)
                    .logarithmic(true)
                    .suffix("×"),
            );
        });
    }
}

/// How the work is turned, and the controller.
fn output_ui(ui: &mut egui::Ui, job: &mut Job) {
    if !crate::ui::section(ui, tr("Machine")) {
        return;
    }
    egui::Grid::new("job_out").num_columns(2).show(ui, |ui| {
        crate::ui::named(ui, tr("Turned to the next side"));
        let now = match &job.turning {
            Turning::Hand => tr("by hand").to_string(),
            Turning::Rotary { axes, .. } => tf!("by the axis {}", tr(axes.name())),
        };
        crate::ui::list(ui, "job_turning", 170.0)
            .selected_text(now)
            .show_ui(ui, |ui| {
                let hand = job.turning == Turning::Hand;
                if ui.selectable_label(hand, tr("by hand")).clicked() {
                    job.turning = Turning::Hand;
                }
                for a in Rotary::ALL {
                    let is = matches!(job.turning, Turning::Rotary { axes, .. } if axes == a);
                    if ui.selectable_label(is, tf!("by the axis {}", tr(a.name()))).clicked() && !is {
                        let was = match &job.turning {
                            Turning::Rotary { centre, .. } => *centre,
                            Turning::Hand => [0.0; 3],
                        };
                        job.turning = Turning::rotary(a);
                        if let Turning::Rotary { centre, .. } = &mut job.turning {
                            *centre = was;
                        }
                    }
                }
            });
        ui.end_row();
        if let Turning::Rotary {
            axes,
            centre,
            flipped,
            ends,
            speed,
            follows,
        } = &mut job.turning
        {
            crate::ui::named(ui, tr("The axes meet at (x, y, z)")).on_hover_text(tr(
                "Where in the model the machine's rotary axes meet: the program counts from there",
            ));
            ui.horizontal_wrapped(|ui| {
                for v in centre {
                    ui.add(egui::DragValue::new(v).speed(0.1));
                }
            });
            ui.end_row();
            crate::ui::named(ui, tr("Counts the other way")).on_hover_text(tr(
                "Tick an axis whose positive turn on your machine is the opposite one; try it without a tool first",
            ));
            ui.horizontal_wrapped(|ui| {
                for (k, l) in axes.letters().iter().enumerate() {
                    ui.checkbox(&mut flipped[k], *l);
                }
            });
            ui.end_row();
            for (k, l) in axes.letters().iter().enumerate() {
                crate::ui::named(ui, &tf!("{} turns from, to (°)", l)).on_hover_text(tr(
                    "As far as the machine lets it; both 0: without end",
                ));
                ui.horizontal_wrapped(|ui| {
                    for v in &mut ends[k] {
                        ui.add(egui::DragValue::new(v).speed(1.0).range(-36000.0..=36000.0));
                    }
                    crate::ui::named(ui, tr("at °/min"));
                    ui.add(egui::DragValue::new(&mut speed[k]).speed(50.0).range(1.0..=1e6));
                });
                ui.end_row();
            }
            ui.label("");
            // (its text goes on over more lines there)
            ui.vertical(|ui| {
            ui.checkbox(follows, tr("The control keeps the tool's tip on its way (TCP)"))
                .on_hover_text(tr("G43.4 on Fanuc, G234 on Haas, the machine's kinematics on LinuxCNC; without it the program itself makes up for the turning table. A turning head cannot do without."));
            });
            ui.end_row();
        }
        limit_rows(ui, &mut job.cutting);
        crate::ui::named(ui, tr("Controller"));
        let chosen = job.output.chosen();
        let name = match &chosen {
            Chosen::Known(d) => tr(d.name()).to_string(),
            Chosen::Own(c) => c.name.clone(),
        };
        if let Some(c) = super::controllers::controller_list(ui, "job_post", &name, nurbix_mesh::post::Machine::Mill) {
            job.output.take(&c);
        }
        ui.end_row();
        // (the project has a copy of its own: the library's may have changed since)
        if let Chosen::Own(c) = &chosen {
            let library = crate::controls::all();
            let now = library.iter().find(|o| o.control.name == c.name);
            if let Some(o) = now.filter(|o| o.control != *c && o.control.style().is_ok()) {
                ui.label("");
                if ui
                    .button(tr("Take the library's"))
                    .on_hover_text(tr("This project has the controller as it was; the one of that name in your library has been changed since"))
                    .clicked()
                {
                    job.output.take(&Chosen::Own(o.control.clone()));
                }
                ui.end_row();
            }
        }
        let numbered = chosen.post().map(|p| p.style().numbered()).unwrap_or_default();
        ui.label("");
        ui.vertical(|ui| {
            ui.checkbox(&mut job.output.coolant, tr("Flood coolant"));
            ui.checkbox(&mut job.output.apart, tr("A file for each setup"));
            if numbered.1 {
                ui.checkbox(&mut job.output.line_numbers, tr("Line numbers"));
            }
        });
        ui.end_row();
        if numbered.0 {
            crate::ui::named(ui, tr("Program number"));
            ui.add(egui::DragValue::new(&mut job.output.program).range(1..=9999));
            ui.end_row();
        }
        value(
            ui,
            tr("Arc tolerance (mm)"),
            &mut job.output.arc_tolerance,
            0.001,
            [0.0, 1.0],
        );
    });
}
