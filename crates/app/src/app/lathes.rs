//! CAM ▸ Turning: the window of the project's turning job (see [`crate::lathe`]): the bar, the
//! clampings and their operations, the toolpaths worked out and looked at move by move, and the
//! G-code of it all.

use super::NurbixApp;
use crate::controls::Chosen;
use crate::gpu::LineVertex;
use crate::i18n::{tf, tr, tr_said};
use crate::job::What as Milled;
use crate::job_show::{shape, tone, Solid};
use crate::job_speeds::Cutting;
use crate::lathe::{self, bar_for, usual, Input, Job, Op, Planned, Setup, What};
use crate::lathe_live::{offered, view, Driven, Way};
use crate::lathe_show::{axes, paths, solid, Lie, Player};
use crate::lathe_speeds::{load, set, set_all, troubles};
use crate::lathe_tools::{load_lathe_tools, save_lathe_tools, LatheKind, LatheTool};
use crate::model::refresh_cache;
use crate::tooling::{load_library, num, ToolDef};
use eframe::egui::{self, Color32, RichText};
use nurbix_mesh::control::Style;
use nurbix_mesh::post::Machine;
use std::sync::Arc;

/// A job worked out: the job and the body as they were, the outcome.
pub struct Outcome {
    job: Job,
    bodies: Vec<(u64, u64)>,
    input: Arc<Input>,
    planned: Arc<Planned>,
}

#[derive(Clone, Copy, PartialEq)]
struct Show {
    material: bool,
    paths: bool,
    compare: bool,
}

/// The window's state.
pub struct LatheState {
    pub open: bool,
    setup: usize,
    op: Option<usize>,
    outcome: Option<Outcome>,
    show: Show,
    player: Option<Player>,
    playing: bool,
    speed: f64,
    solid: Option<Solid>,
    lines: Vec<LineVertex>,
    drawn: Option<(usize, Option<usize>, Show)>,
    /// The job as the last undo step left it.
    pub rest: Option<Job>,
    pub library: Option<Vec<LatheTool>>,
    /// The mills and drills of the milling library, for driven tools.
    mills: Option<Vec<ToolDef>>,
}

impl Default for LatheState {
    fn default() -> Self {
        LatheState {
            open: false,
            setup: 0,
            op: None,
            outcome: None,
            show: Show {
                material: true,
                paths: true,
                compare: false,
            },
            player: None,
            playing: false,
            speed: 10.0,
            solid: None,
            lines: Vec::new(),
            drawn: None,
            rest: None,
            library: None,
            mills: None,
        }
    }
}

enum Do {
    Work,
    Suggest,
    Speeds,
    Say(String),
    Save,
    Sheet,
    Part,
    AddSetup,
    DropSetup(usize),
    AddOp(What),
    AddDriven(Way, Milled),
    DropOp(usize),
    MoveOp(usize, bool),
    Keep(LatheTool),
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

impl NurbixApp {
    /// The window opened; a project without a turning job gets an empty one.
    pub(super) fn open_lathe(&mut self) {
        self.jobs.open = false;
        self.erode.open = false;
        self.lathe.open = true;
        if self.settings.turning.is_none() {
            let part = self.picked_bodies().first().copied();
            let of = part.and_then(|id| self.bodies.iter().find(|b| b.id == id));
            let of = of.or_else(|| self.bodies.iter().find(|b| b.visible));
            let of = of.and_then(|b| Cutting::guess(1000.0 * b.density));
            self.settings.turning = Some(Job {
                part,
                cutting: Cutting {
                    material: of.map_or(String::new(), |m| m.key.into()),
                    ..Cutting::default()
                },
                ..Job::default()
            });
        }
        self.lathe.drawn = None;
        self.upload_pending = true;
    }

    /// For screenshots: a job suggested and worked out, and what `name` asks for shown.
    pub(super) fn lathe_demo(&mut self, name: &str) {
        self.settings.turning = None;
        self.lathe.library = Some(crate::lathe_tools::default_lathe_tools());
        self.open_lathe();
        if let (true, Some(job)) = (name == "lathe-speeds", &mut self.settings.turning) {
            job.cutting.material = "alloy-steel".into();
            job.cutting.power = 3.0;
        }
        let drives = name.starts_with("lathe-driven");
        if let (true, Some(job)) = (drives, &mut self.settings.turning) {
            job.machine.driven = Some(Driven::default());
            self.lathe.mills = Some(crate::tooling::default_library());
        }
        self.lathe_do(Do::Suggest);
        self.lathe.setup = usize::from(name == "lathe-back");
        self.lathe.show.compare = name == "lathe-part";
        self.lathe.op = matches!(name, "lathe-op" | "lathe-speeds").then_some(1);
        // (the first driven tool's operation, and part of the way through it)
        let driven = self
            .settings
            .turning
            .as_ref()
            .filter(|_| drives)
            .and_then(|j| {
                let s = j.setups.get(self.lathe.setup)?;
                (s.ops.iter()).position(|o| matches!(o.what, What::Driven { .. }))
            });
        if let Some(k) = driven.filter(|_| name != "lathe-driven") {
            self.lathe.op = Some(k);
        }
        if name == "lathe-driven-play" {
            self.lathe_do(Do::Play);
            self.lathe.playing = false;
            if let (Some(p), Some(k)) = (&mut self.lathe.player, driven) {
                let to = p.begins(k + 1).unwrap_or(p.total);
                p.go(0.4 * p.begins(k).unwrap_or(0.0) + 0.6 * to);
            }
        }
        if name == "lathe-play" {
            self.lathe_do(Do::Play);
            self.lathe.playing = false;
            if let Some(p) = &mut self.lathe.player {
                p.go(0.45 * p.total);
            }
        }
        self.lathe.drawn = None;
    }

    fn lathe_library(&mut self) -> Vec<LatheTool> {
        (self.lathe.library.get_or_insert_with(load_lathe_tools)).clone()
    }

    fn lathe_mills(&mut self) -> Vec<ToolDef> {
        (self.lathe.mills.get_or_insert_with(load_library)).clone()
    }

    fn lathe_fresh(&self) -> bool {
        self.lathe.outcome.as_ref().is_some_and(|o| {
            let ids: Vec<u64> = o.bodies.iter().map(|b| b.0).collect();
            let same = |j: &Job| *j == o.job || j.but_cutting() == o.job.but_cutting();
            self.settings.turning.as_ref().is_some_and(same) && self.state_of(&ids) == o.bodies
        })
    }

    /// The toolpaths worked out in the background; with `suggest` of a job made up first.
    fn lathe_work(&mut self, suggest: bool) {
        self.when_built(move |app: &mut Self| app.lathe_work_built(suggest));
    }

    fn lathe_work_built(&mut self, suggest: bool) {
        let Some(job) = self.settings.turning.clone() else {
            return;
        };
        refresh_cache(&self.bodies, &mut self.cache);
        let input = match Input::of(&job, &self.bodies, &self.cache) {
            Ok(i) => i,
            Err(e) => {
                self.status = tf!("Turning: {}", tr_said(&e));
                return;
            }
        };
        let (library, mills) = (self.lathe_library(), self.lathe_mills());
        let ids = [input.id];
        let bodies = self.state_of(&ids);
        self.run_task(tr("Turning").into(), &ids, move || {
            let made = match suggest {
                true => lathe::suggest(&job, &input, &library, &mills),
                false => lathe::plan(&job, &input).map(|p| (job.clone(), p)),
            };
            Box::new(move |app: &mut Self| {
                if app.settings.turning.as_ref() != Some(&job) {
                    app.status = tr("Turning: changed meanwhile, work it out again").into();
                    return;
                }
                app.lathe_take(input, bodies, made);
            })
        });
    }

    fn lathe_take(
        &mut self,
        input: Input,
        bodies: Vec<(u64, u64)>,
        made: Result<(Job, Planned), String>,
    ) {
        match made {
            Ok((job, p)) => {
                let (mut good, mut bad) = (0, 0);
                for o in p.setups.iter().flat_map(|s| &s.ops) {
                    match &o.made {
                        Ok(m) if m.troubles.is_empty() => good += 1,
                        Err(e) if lathe::idle(e) => {}
                        _ => bad += 1,
                    }
                }
                let time = super::gview::duration(p.seconds);
                self.status = if bad == 0 {
                    tf!("Turning: {} operations, {}", good, time)
                } else {
                    tf!(
                        "Turning: {} operations, {}; {} of them need a look",
                        good + bad,
                        time,
                        bad
                    )
                };
                self.settings.turning = Some(job.clone());
                self.lathe.outcome = Some(Outcome {
                    job,
                    bodies,
                    input: Arc::new(input),
                    planned: Arc::new(p),
                });
            }
            Err(e) => {
                self.lathe.outcome = None;
                self.status = tf!("Turning: {}", tr_said(&e));
            }
        }
        (self.lathe.player, self.lathe.playing, self.lathe.drawn) = (None, false, None);
        self.upload_pending = true;
    }

    fn lathe_do(&mut self, what: Do) {
        let library = self.lathe_library();
        let picked = self.picked_bodies();
        let Some(mut job) = self.settings.turning.clone() else {
            return;
        };
        let at = self.lathe.setup;
        match what {
            Do::Work => return self.lathe_work(false),
            Do::Suggest => {
                (self.lathe.setup, self.lathe.op) = (0, None);
                return self.lathe_work(true);
            }
            Do::Say(said) => {
                self.status = said;
                return;
            }
            Do::Speeds => {
                let (n, wrong) = set_all(&mut job);
                self.status = match wrong.first() {
                    None => tf!("Turning: {} operations run by the material", n),
                    Some(w) => tf!("Turning: {}", tr_said(w)),
                };
            }
            Do::Save => return self.lathe_save(),
            Do::Sheet => return self.lathe_sheet(),
            Do::Play => return self.lathe_play(),
            Do::Close => {
                self.lathe.open = false;
                (self.lathe.player, self.lathe.playing) = (None, false);
                self.lathe.drawn = None;
                self.upload_pending = true;
                return;
            }
            Do::Part => match picked.first() {
                Some(&id) => job.part = Some(id),
                None => self.status = tr("Select a body first").into(),
            },
            Do::AddSetup => {
                let turned = job.setups.len() % 2 == 1;
                let last = job.setups.last();
                job.setups.push(Setup {
                    name: tr(if turned { "Back" } else { "Front" }).to_string(),
                    turned,
                    offset: (job.setups.len() as u32).min(5),
                    held: last.map_or(-50.0, |s| s.held),
                    to: last.map_or(-40.0, |s| s.to),
                    ops: Vec::new(),
                });
                (self.lathe.setup, self.lathe.op) = (job.setups.len() - 1, None);
            }
            Do::DropSetup(k) => {
                job.setups.remove(k);
                (self.lathe.setup, self.lathe.op) = (k.saturating_sub(1), None);
                job.drop_unused_tools();
            }
            Do::AddDriven(way, what) => {
                let mills = self.lathe_mills();
                let fits = |t: &&ToolDef| what.takes(t);
                let Some(tool) = (job.mills.iter().chain(&mills).find(fits)).cloned() else {
                    return;
                };
                let number = job.with_mill(&tool, &way);
                let mut op = crate::job::Op::new(what, &ToolDef { number, ..tool });
                // (to the far side is through the work)
                op.depth = crate::job::Depth::Under { top: 5.0 };
                if let Some(s) = job.setups.get_mut(at) {
                    s.ops.push(Op::driven(way, op));
                    self.lathe.op = Some(s.ops.len() - 1);
                }
            }
            Do::AddOp(what) => {
                let Some(kind) = what.takes() else { return };
                let tool = (job.tools.iter().chain(&library).find(|t| t.kind == kind)).cloned();
                let tool = tool.unwrap_or(LatheTool {
                    kind,
                    width: 3.0,
                    diameter: 10.0,
                    ..LatheTool::default()
                });
                let number = job.with_tool(&tool);
                let tool = LatheTool { number, ..tool };
                if let Some(s) = job.setups.get_mut(at) {
                    s.ops.push(Op::new(what, &tool));
                    self.lathe.op = Some(s.ops.len() - 1);
                }
            }
            Do::DropOp(k) => {
                if let Some(s) = job.setups.get_mut(at) {
                    s.ops.remove(k);
                }
                self.lathe.op = None;
                job.drop_unused_tools();
            }
            Do::MoveOp(k, up) => {
                let to = if up { k.wrapping_sub(1) } else { k + 1 };
                if let Some(s) = job.setups.get_mut(at) {
                    if to < s.ops.len() {
                        s.ops.swap(k, to);
                        self.lathe.op = Some(to);
                    }
                }
            }
            Do::Keep(tool) => {
                let mut all = library;
                match all
                    .iter_mut()
                    .find(|t| t.number == tool.number && t.kind == tool.kind)
                {
                    Some(t) => *t = tool,
                    None => all.push(tool),
                }
                self.status = match save_lathe_tools(&all) {
                    Ok(()) => tr("Tool library saved").into(),
                    Err(e) => tf!("Tool library not saved: {}", e),
                };
                self.lathe.library = Some(all);
                return;
            }
        }
        self.settings.turning = Some(job);
        self.dirty = true;
        self.lathe.drawn = None;
        self.upload_pending = true;
    }

    fn lathe_save(&mut self) {
        let Some(o) = self.lathe.outcome.as_ref().filter(|_| self.lathe_fresh()) else {
            self.status = tr("Turning: work it out first").into();
            return;
        };
        let (job, planned) = (o.job.clone(), o.planned.clone());
        let Some(path) =
            super::cam::gcode_dialog("turning", &Style::standard(job.output.dialect()).extension)
        else {
            return;
        };
        self.status = match lathe::write_files(&job, &planned, &path) {
            Ok(said) => said.join("; "),
            Err(e) => tf!("Turning: {}", tr_said(&e)),
        };
    }

    fn lathe_sheet(&mut self) {
        let Some(o) = self.lathe.outcome.as_ref().filter(|_| self.lathe_fresh()) else {
            return;
        };
        let name = tr("Setup sheet").to_string();
        let file = rfd::FileDialog::new()
            .add_filter("HTML", &["html"])
            .set_file_name(format!("{name}.html"));
        let Some(path) = file.save_file() else { return };
        let title = format!("{name}: {}", o.input.name);
        let page = lathe::sheet(&o.job, &o.input, &o.planned, &title);
        self.status = match std::fs::write(&path, page) {
            Ok(()) => tf!("Saved {}", path.display()),
            Err(e) => tf!("Not saved: {}", e),
        };
    }

    fn lathe_play(&mut self) {
        if let Some(p) = &mut self.lathe.player {
            let done = p.at >= p.total;
            self.lathe.playing = !self.lathe.playing || done;
            if done {
                p.go(0.0);
            }
            return;
        }
        let Some(o) = &self.lathe.outcome else { return };
        let s = o
            .planned
            .setups
            .iter()
            .find(|s| s.index == self.lathe.setup);
        self.lathe.player = s.and_then(|s| Player::new(&o.job, s));
        self.lathe.playing = self.lathe.player.is_some();
        (self.lathe.show.material, self.lathe.show.compare) = (true, false);
        self.lathe.drawn = None;
        self.upload_pending = true;
    }

    /// The player moved on, and what is drawn of the job brought up to date.
    pub(super) fn lathe_tick(&mut self, ctx: &egui::Context) {
        if !self.lathe.open {
            return;
        }
        if self.lathe.playing {
            if let Some(p) = &mut self.lathe.player {
                let dt = ctx.input(|i| i.stable_dt).min(0.1) as f64;
                p.go(p.at + dt * self.lathe.speed);
                self.lathe.playing = p.at < p.total;
                self.lathe.drawn = None;
                ctx.request_repaint();
            }
        }
        let key = (self.lathe.setup, self.lathe.op, self.lathe.show);
        if self.lathe.drawn == Some(key) {
            return;
        }
        self.lathe.drawn = Some(key);
        (self.lathe.solid, self.lathe.lines) = (None, Vec::new());
        self.upload_pending = true;
        let Some(o) = &self.lathe.outcome else { return };
        let Some(s) = o
            .planned
            .setups
            .iter()
            .find(|s| s.index == self.lathe.setup)
        else {
            return;
        };
        let op = (self.lathe.op).and_then(|o| s.ops.iter().position(|p| p.index == o));
        if self.lathe.show.material {
            self.lathe.solid = Some(match &self.lathe.player {
                Some(p) => p.solid(),
                None => {
                    let n = op.map_or(s.ops.len(), |k| k + 1);
                    let compare = self.lathe.show.compare;
                    match s.stands(n) {
                        Some(now) => {
                            let front = view(&s.lie, None);
                            let part = compare.then(|| front.mesh(&o.input.mesh()));
                            shape(now, &front, part.as_ref())
                        }
                        None => solid(s.after(n), &Lie::of(s), compare.then_some(&*s.part)),
                    }
                }
            });
        }
        if self.lathe.show.paths && !self.lathe.playing {
            self.lathe.lines = paths(s, op);
        }
        let held = o.job.setups.get(s.index).map_or(0.0, |s| s.held);
        let size = 1.4 * s.start.radius();
        self.lathe.lines.extend(axes(s, held, size));
    }

    /// What of the job goes into the scene, and whether the bodies are drawn too.
    pub(super) fn lathe_drawn(&self) -> Option<(Option<&Solid>, &[LineVertex], bool)> {
        self.lathe.open.then(|| {
            let solid = self.lathe.solid.as_ref();
            (solid, &self.lathe.lines[..], solid.is_none())
        })
    }

    /// The body whose place the material takes in the view.
    pub(super) fn lathe_part(&self) -> Option<u64> {
        let o = self.lathe.outcome.as_ref();
        (self.lathe.open).then(|| o.map(|o| o.input.id)).flatten()
    }

    pub(super) fn lathe_ui(&mut self, ctx: &egui::Context) {
        if !self.lathe.open {
            return;
        }
        let Some(mut job) = self.settings.turning.clone() else {
            // (the project was changed for another one)
            self.lathe.open = false;
            return;
        };
        let (library, mills) = (self.lathe_library(), self.lathe_mills());
        let fresh = self.lathe_fresh();
        let before = job.clone();
        let part = job
            .part
            .and_then(|id| self.bodies.iter().find(|b| b.id == id));
        let part = part.map(|b| b.name.clone());
        let mut ask: Vec<Do> = Vec::new();
        let outcome = (self.lathe.outcome.as_ref()).map(|o| (o.planned.clone(), o.input.clone()));
        let state = &mut self.lathe;
        state.setup = state.setup.min(job.setups.len().saturating_sub(1));
        crate::ui::task_window(tr("Turning")).show(ctx, |ui| {
            let input = outcome.as_ref().map(|(_, i)| &**i);
            bar_ui(ui, &mut job, part.as_deref(), input, &mut ask);
            ui.separator();
            let planned = outcome.as_ref().filter(|_| fresh).map(|(p, _)| &**p);
            setups_ui(ui, &mut job, state, planned, &mut ask);
            if let Some(op) = state.op {
                op_ui(ui, &mut job, (state.setup, op), &library, &mills, &mut ask);
            }
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                let some = job.setups.iter().any(|s| s.ops.iter().any(|o| o.on));
                if ui
                    .add_enabled(some, egui::Button::new(tr("Work out")))
                    .on_hover_text(tr("Toolpaths of every operation, each out of the material the ones before it left, checked against the part and the chuck"))
                    .clicked()
                {
                    ask.push(Do::Work);
                }
                let text = match some {
                    true => tr("Suggest again"),
                    false => tr("Suggest the job"),
                };
                if ui
                    .button(text)
                    .on_hover_text(tr("The bar, one or two clampings and their operations, with tools of your library: facing, drilling, roughing, finishing, grooves, threads and parting off"))
                    .clicked()
                {
                    ask.push(Do::Suggest);
                }
                if ui
                    .add_enabled(
                        some && job.cutting.material().is_some(),
                        egui::Button::new(tr("Speeds by the material")),
                    )
                    .on_hover_text(tr("Speed and feeds of every operation as the material, its tool and the machine ask for them, and cuts no deeper than suits the insert"))
                    .on_disabled_hover_text(tr("Say above what the part is made of"))
                    .clicked()
                {
                    ask.push(Do::Speeds);
                }
            });
            match (&outcome, fresh) {
                (Some((p, _)), true) => outcome_ui(ui, p, state, &mut ask),
                (Some(_), false) => {
                    ui.weak(tr("Changed since it was worked out."));
                }
                _ => {}
            }
            ui.separator();
            machine_ui(ui, &mut job);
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
            self.settings.turning = Some(job);
            self.dirty = true;
        }
        for a in ask {
            self.lathe_do(a);
        }
    }
}

/// The part and the bar.
fn bar_ui(
    ui: &mut egui::Ui,
    job: &mut Job,
    part: Option<&str>,
    input: Option<&Input>,
    ask: &mut Vec<Do>,
) {
    if !crate::ui::section(ui, tr("Work")) {
        return;
    }
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Part"));
        ui.strong(part.unwrap_or(tr("the visible body")));
        if ui.small_button(tr("The selected one")).clicked() {
            ask.push(Do::Part);
        }
    });
    if let Some(i) = input {
        ui.weak(tf!(
            "{} mm across, {} mm long",
            num((2.0 * i.ends[0].radius() * 1000.0).round() / 1000.0),
            num((i.length * 1000.0).round() / 1000.0)
        ));
        if i.round < 0.995 {
            let pct = (100.0 * i.round).round();
            ui.weak(match job.machine.driven {
                None => tf!("{} % of its surface goes round the axis; the rest (flats, keyways, holes across) is not turned.", pct),
                Some(_) => tf!("{} % of its surface goes round the axis; the rest (flats, keyways, holes across) is for the driven tools.", pct),
            });
        }
    }
    ui.checkbox(&mut job.flip, tr("The other end first"));
    egui::Grid::new("lathe_bar").num_columns(2).show(ui, |ui| {
        let b = &mut job.blank;
        crate::ui::named(ui, tr("Bar diameter (mm)"))
            .on_hover_text(tr("0: the next size bars come in"));
        ui.horizontal_wrapped(|ui| {
            ui.add(
                egui::DragValue::new(&mut b.diameter)
                    .speed(0.5)
                    .range(0.0..=2000.0),
            );
            if let Some(i) = input {
                let next = bar_for(2.0 * i.ends[0].radius());
                if b.diameter != next && ui.small_button(num(next)).clicked() {
                    b.diameter = next;
                }
            }
        });
        ui.end_row();
        let wide = [0.0, 2000.0];
        value(ui, tr("Its hole (mm)"), &mut b.hole, 0.5, wide);
        value(ui, tr("More before the face (mm)"), &mut b.front, 0.1, wide);
        value(ui, tr("More behind the back (mm)"), &mut b.back, 0.5, wide);
        super::speeds::material_rows(ui, "lathe_stuff", &mut job.cutting);
        ui.label("");
        ui.checkbox(&mut b.sawn, tr("Sawn to length"))
            .on_hover_text(tr(
                "Not parted off: the suggestion turns it end for end instead",
            ));
        ui.end_row();
    });
}

/// Under an operation's feeds: what they ask of the tool and the machine, and a button that sets
/// them by the material.
fn speeds_ui(ui: &mut egui::Ui, job: &Job, op: &mut Op, ask: &mut Vec<Do>) {
    let Some(t) = job.tools.iter().find(|t| t.number == op.tool) else {
        return;
    };
    let most = job.machine.most;
    if ui
        .add_enabled(
            job.cutting.material().is_some(),
            egui::Button::new(tr("By the material")),
        )
        .on_disabled_hover_text(tr("Say above what the part is made of"))
        .clicked()
    {
        let said = match set(op, t, &job.cutting, most) {
            Ok(s) => s.iter().map(|s| tr_said(s)).collect::<Vec<_>>().join("; "),
            Err(e) => tr_said(&e),
        };
        ask.push(Do::Say(said));
    }
    let colours = crate::ui::palette(ui.ctx());
    if let Some(l) = load(op, t, &job.cutting) {
        let text = RichText::new(crate::job_speeds::line(&l, false)).small();
        ui.label(text.color(colours.text_dim));
    }
    for w in troubles(op, t, &job.cutting, most) {
        ui.label(RichText::new(tr_said(&w)).small().color(colours.warn));
    }
}

/// The clampings and the operations of the picked one.
fn setups_ui(
    ui: &mut egui::Ui,
    job: &mut Job,
    state: &mut LatheState,
    planned: Option<&Planned>,
    ask: &mut Vec<Do>,
) {
    if !crate::ui::section(ui, tr("Setups")) {
        return;
    }
    ui.horizontal_wrapped(|ui| {
        for (k, s) in job.setups.iter().enumerate() {
            let text = format!("{} {}", k + 1, s.name);
            if ui.selectable_label(state.setup == k, text).clicked() && state.setup != k {
                (state.setup, state.op) = (k, None);
                (state.player, state.playing) = (None, false);
            }
        }
        if ui.button(tr("+ Setup")).clicked() {
            ask.push(Do::AddSetup);
        }
    });
    let k = state.setup;
    let all = job.clone();
    let Some(s) = job.setups.get_mut(k) else {
        return;
    };
    ui.checkbox(&mut s.turned, tr("Turned end for end"));
    egui::Grid::new("lathe_setup")
        .num_columns(2)
        .show(ui, |ui| {
            crate::ui::named(ui, tr("Name"));
            ui.text_edit_singleline(&mut s.name);
            ui.end_row();
            crate::ui::named(ui, tr("The chuck holds it behind (Z)"));
            ui.add(
                egui::DragValue::new(&mut s.held)
                    .speed(0.5)
                    .range(-5000.0..=0.0),
            );
            ui.end_row();
            crate::ui::named(ui, tr("Turned outside as far as (Z)"));
            ui.add(
                egui::DragValue::new(&mut s.to)
                    .speed(0.5)
                    .range(-5000.0..=0.0),
            );
            ui.end_row();
            crate::ui::named(ui, tr("Work offset"));
            crate::ui::list(ui, "lathe_offset", 90.0)
                .selected_text(format!("G{}", 54 + s.offset))
                .show_ui(ui, |ui| {
                    for o in 0..6 {
                        ui.selectable_value(&mut s.offset, o, format!("G{}", 54 + o));
                    }
                });
            ui.end_row();
        });
    let done = planned.and_then(|p| p.setups.iter().find(|x| x.index == k));
    let red = Color32::from_rgb(230, 80, 60);
    for n in done.iter().flat_map(|d| &d.notes) {
        let amber = Color32::from_rgb(230, 160, 40);
        ui.add(egui::Label::new(RichText::new(n).color(amber)).wrap());
    }
    for (i, op) in s.ops.iter_mut().enumerate() {
        let worked = done.and_then(|d| d.ops.iter().position(|o| o.index == i).map(|n| (d, n)));
        ui.horizontal(|ui| {
            ui.checkbox(&mut op.on, "");
            if let Some((_, n)) = worked {
                let c = tone(n).map(|v| (v * 255.0) as u8);
                ui.colored_label(Color32::from_rgb(c[0], c[1], c[2]), "■");
            }
            let mut text = RichText::new(format!("{} {}", i + 1, op.told(&all)));
            if !op.on {
                text = text.weak();
            }
            let bad = worked.is_some_and(|(d, n)| match &d.ops[n].made {
                Ok(m) => !m.troubles.is_empty(),
                Err(e) => !lathe::idle(e),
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
            Err(e) if lathe::idle(e) => {
                ui.weak(tr_said(e));
            }
            Err(e) => {
                ui.colored_label(red, tr_said(e));
            }
            Ok(m) => {
                for t in &m.troubles {
                    ui.add(egui::Label::new(RichText::new(t).color(red)).wrap());
                }
                if state.op == Some(i) {
                    ui.weak(tf!(
                        "{}, removes {} mm³",
                        super::gview::duration(m.seconds),
                        m.report.removed.round()
                    ));
                }
            }
        }
    }
    ui.horizontal_wrapped(|ui| {
        ui.menu_button(tr("+ Operation"), |ui| {
            for w in usual() {
                if ui.button(tr(w.label())).clicked() {
                    ask.push(Do::AddOp(w));
                    ui.close();
                }
            }
            ui.separator();
            let has = all.machine.driven.is_some();
            for way in [Way::Side { at: Vec::new() }, Way::Front] {
                let text = match way {
                    Way::Front => tr("Driven tool from the front"),
                    Way::Side { .. } => tr("Driven tool from the side"),
                };
                ui.add_enabled_ui(has, |ui| {
                    ui.menu_button(text, |ui| {
                        for w in offered() {
                            if ui.button(tr(w.label())).clicked() {
                                ask.push(Do::AddDriven(way.clone(), w));
                                ui.close();
                            }
                        }
                    })
                    .response
                    .on_disabled_hover_text(tr(
                        "Say under Machine that the lathe has driven tools",
                    ));
                });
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
        } else if ui
            .small_button("×")
            .on_hover_text(tr("remove the setup"))
            .clicked()
        {
            ask.push(Do::DropSetup(k));
        }
    });
}

/// The fields of the picked operation and of its tool.
fn op_ui(
    ui: &mut egui::Ui,
    job: &mut Job,
    (setup, k): (usize, usize),
    library: &[LatheTool],
    mills: &[ToolDef],
    ask: &mut Vec<Do>,
) {
    let Some(mut op) = job.setups.get(setup).and_then(|s| s.ops.get(k)).cloned() else {
        return;
    };
    if !crate::ui::section(ui, tr("Operation")) {
        return;
    }
    let Some(takes) = op.what.takes() else {
        return driven_op_ui(ui, job, (setup, k), mills, ask);
    };
    egui::Grid::new("lathe_op").num_columns(2).show(ui, |ui| {
        crate::ui::named(ui, tr("Tool"));
        let own = job.tools.iter().find(|t| t.number == op.tool).cloned();
        let shown = own.as_ref().map_or_else(|| "?".into(), LatheTool::told);
        crate::ui::list(ui, "lathe_tool", 170.0)
            .selected_text(shown)
            .show_ui(ui, |ui| {
                let mut chosen = None;
                for t in job.tools.iter().filter(|t| t.kind == takes) {
                    if ui.selectable_label(t.number == op.tool, t.told()).clicked() {
                        chosen = Some(t.clone());
                    }
                }
                let known = |t: &LatheTool| job.tools.contains(t);
                for t in library.iter().filter(|t| t.kind == takes && !known(t)) {
                    let text = tf!("{}, from the library", t.told());
                    if ui.selectable_label(false, text).clicked() {
                        chosen = Some(t.clone());
                    }
                }
                if let Some(t) = chosen {
                    let number = job.with_tool(&t);
                    op = Op {
                        to: op.to,
                        ..Op::new(op.what.clone(), &LatheTool { number, ..t })
                    };
                }
            });
        ui.end_row();
        value(ui, tr("Speed (m/min)"), &mut op.speed, 1.0, [1.0, 2000.0]);
        value(ui, tr("Feed (mm/turn)"), &mut op.feed, 0.005, [0.001, 5.0]);
        value(
            ui,
            tr("Feed into the work (mm/turn)"),
            &mut op.plunge,
            0.005,
            [0.001, 5.0],
        );
        ui.label("");
        ui.vertical(|ui| speeds_ui(ui, job, &mut op, ask));
        ui.end_row();
        what_ui(ui, &mut op.what);
        let ranged = matches!(
            op.what,
            What::Rough { .. } | What::Finish { .. } | What::Groove { .. }
        );
        if ranged {
            crate::ui::named(ui, tr("Only as far as (Z)"));
            ui.horizontal_wrapped(|ui| {
                let mut on = op.to.is_some();
                if ui.checkbox(&mut on, "").changed() {
                    op.to = on.then_some(-10.0);
                }
                if let Some(z) = &mut op.to {
                    ui.add(egui::DragValue::new(z).speed(0.5).range(-5000.0..=0.0));
                }
            });
            ui.end_row();
        }
    });
    if let Some(t) = job.tools.iter_mut().find(|t| t.number == op.tool) {
        ui.label(RichText::new(tr("Tool")).strong());
        egui::Grid::new("lathe_tool_is")
            .num_columns(2)
            .show(ui, |ui| {
                tool_ui(ui, t);
            });
        ui.weak(tr("A length of 0 is not known: it is not checked."));
        if ui
            .small_button(tr("Keep in the library"))
            .on_hover_text(tr("With the speed and the feeds of this operation"))
            .clicked()
        {
            ask.push(Do::Keep(LatheTool {
                speed: op.speed,
                feed: op.feed,
                plunge: op.plunge,
                ..t.clone()
            }));
        }
    }
    if let Some(o) = job.setups.get_mut(setup).and_then(|s| s.ops.get_mut(k)) {
        *o = op;
    }
}

/// The fields of a driven tool's operation: which way it comes, then those of milling.
fn driven_op_ui(
    ui: &mut egui::Ui,
    job: &mut Job,
    (setup, k): (usize, usize),
    library: &[ToolDef],
    ask: &mut Vec<Do>,
) {
    let cutting = job.driven_cutting();
    let tools = job.mills.clone();
    let op = job.setups.get_mut(setup).and_then(|s| s.ops.get_mut(k));
    let Some(What::Driven { way, mill }) = op.map(|o| &mut o.what) else {
        return;
    };
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("The tool comes"));
        let front = *way == Way::Front;
        if ui.radio(front, tr("from the front")).clicked() && !front {
            *way = Way::Front;
        }
        if ui.radio(!front, tr("from the side")).clicked() && front {
            *way = Way::Side { at: Vec::new() };
        }
    });
    if let Way::Side { at } = way {
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("With the spindle at (°)"));
            let mut own = !at.is_empty();
            if ui
                .checkbox(&mut own, "")
                .on_hover_text(tr(
                    "Not ticked: at every angle there is something for the tool to do",
                ))
                .changed()
            {
                *at = if own { vec![0.0] } else { Vec::new() };
            }
            let mut gone = None;
            for (i, c) in at.iter_mut().enumerate() {
                ui.add(
                    egui::DragValue::new(c)
                        .speed(1.0)
                        .range(-360.0..=360.0)
                        .max_decimals(4),
                );
                if ui.small_button("×").clicked() {
                    gone = Some(i);
                }
            }
            if let Some(i) = gone {
                at.remove(i);
            }
            if at.is_empty() {
                ui.weak(tr("wherever there is something to do"));
            } else if ui.small_button("+").clicked() {
                at.push(0.0);
            }
        });
    }
    let came = way.clone();
    // (the rest is a milling job's: one made up of this operation and its tools)
    let mut one = crate::job::Job {
        tools,
        cutting,
        setups: vec![crate::job::Setup::new(String::new(), [0.0, 0.0, 1.0], 0)],
        ..crate::job::Job::default()
    };
    one.setups[0].ops.push((**mill).clone());
    if let Some(said) = super::jobs::driven_ui(ui, &mut one, library) {
        ask.push(Do::Say(said));
    }
    let Some(now) = one.setups.pop().and_then(|mut s| s.ops.pop()) else {
        return;
    };
    let chosen = one.tools.iter().find(|t| t.number == now.tool).cloned();
    let was = job.mills.iter().any(|t| t.number == now.tool);
    if was {
        // (a tool's own sizes changed there)
        if let (Some(t), Some(own)) = (chosen, job.mills.iter_mut().find(|t| t.number == now.tool))
        {
            *own = t;
        }
    }
    let number = match one.tools.iter().find(|t| t.number == now.tool) {
        Some(t) if !was => job.with_mill(t, &came),
        _ => now.tool,
    };
    let op = job.setups.get_mut(setup).and_then(|s| s.ops.get_mut(k));
    if let Some(op) = op {
        op.tool = number;
        if let What::Driven { mill, .. } = &mut op.what {
            **mill = crate::job::Op {
                tool: number,
                ..now
            };
        }
    }
}

/// A tool's own fields (rows of a grid).
fn tool_ui(ui: &mut egui::Ui, t: &mut LatheTool) {
    crate::ui::named(ui, tr("Number"));
    // (its operations follow it)
    ui.label(format!("T{}", t.number));
    ui.end_row();
    crate::ui::named(ui, tr("Name"));
    ui.text_edit_singleline(&mut t.name);
    ui.end_row();
    let long = [0.0, 1000.0];
    if t.kind.insert() {
        value(ui, tr("Nose radius (mm)"), &mut t.nose, 0.05, [0.0, 25.0]);
        value(
            ui,
            tr("Entering angle (°)"),
            &mut t.lead,
            0.5,
            [15.0, 120.0],
        );
        value(ui, tr("Point angle (°)"), &mut t.point, 0.5, [10.0, 150.0]);
    }
    if t.kind.blade() {
        value(ui, tr("Width (mm)"), &mut t.width, 0.05, [0.1, 50.0]);
        value(
            ui,
            tr("Corner radius (mm)"),
            &mut t.corner,
            0.01,
            [0.0, 10.0],
        );
        value(ui, tr("Cuts as deep as (mm)"), &mut t.depth, 0.5, long);
    }
    if t.kind == LatheKind::Drill {
        value(ui, tr("Diameter (mm)"), &mut t.diameter, 0.1, [0.1, 200.0]);
        value(ui, tr("Point angle (°)"), &mut t.point, 0.5, [10.0, 180.0]);
        ui.label("");
        ui.checkbox(&mut t.carbide, tr("Of carbide"))
            .on_hover_text(tr("If not ticked, of high-speed steel"));
        ui.end_row();
    }
    if t.kind.inner() {
        value(
            ui,
            tr("Narrowest hole it goes into (mm)"),
            &mut t.least,
            0.5,
            long,
        );
    }
    if t.kind.inner() || t.kind == LatheKind::Drill {
        value(ui, tr("Reaches (mm)"), &mut t.reach, 0.5, long);
    }
}

/// The fields of what an operation does (rows of a grid).
fn what_ui(ui: &mut egui::Ui, what: &mut What) {
    let deep = [0.01, 50.0];
    let peck_ui = |ui: &mut egui::Ui, v: &mut f64| {
        value(ui, tr("Peck (mm, 0: none)"), v, 0.1, [0.0, 200.0]);
    };
    match what {
        What::Face { depth, leave } => {
            value(ui, tr("Depth of cut (mm)"), depth, 0.05, deep);
            value(ui, tr("Leave (mm)"), leave, 0.01, [0.0, 50.0]);
        }
        What::Rough { depth, leave, .. } => {
            value(ui, tr("Depth of cut (mm)"), depth, 0.05, deep);
            value(ui, tr("Leave (mm)"), leave, 0.01, [0.0, 50.0]);
        }
        What::Finish { leave, .. } => {
            value(ui, tr("Leave (mm)"), leave, 0.01, [0.0, 50.0]);
        }
        What::Groove { peck, over, .. } => {
            value(
                ui,
                tr("Only where more is left than (mm)"),
                over,
                0.05,
                [0.0, 10.0],
            );
            peck_ui(ui, peck);
        }
        What::Drill { tip, peck } => {
            crate::ui::named(ui, tr("Its tip goes to (Z)"));
            ui.horizontal_wrapped(|ui| {
                let mut own = tip.is_none();
                if ui.checkbox(&mut own, tr("the hole's end")).changed() {
                    *tip = (!own).then_some(-10.0);
                }
                if let Some(z) = tip {
                    ui.add(egui::DragValue::new(z).speed(0.5).range(-5000.0..=0.0));
                }
            });
            ui.end_row();
            peck_ui(ui, peck);
        }
        What::Thread {
            major,
            pitch,
            from,
            to,
            passes,
            spring,
            ..
        } => {
            value(ui, tr("Nominal diameter (mm)"), major, 0.5, [0.5, 1000.0]);
            value(ui, tr("Pitch (mm)"), pitch, 0.05, [0.05, 50.0]);
            let along = [-5000.0, 0.0];
            value(ui, tr("From (Z)"), from, 0.5, along);
            value(ui, tr("To (Z)"), to, 0.5, along);
            crate::ui::named(ui, tr("Passes"))
                .on_hover_text(tr("0: as many as usual for the pitch"));
            ui.horizontal_wrapped(|ui| {
                ui.add(egui::DragValue::new(passes).range(0..=100));
                crate::ui::named(ui, tr("and at full depth"));
                ui.add(egui::DragValue::new(spring).range(0..=20));
            });
            ui.end_row();
        }
        What::PartOff { peck, leave } => {
            value(ui, tr("Leave on the back (mm)"), leave, 0.05, [0.0, 50.0]);
            peck_ui(ui, peck);
        }
        What::Driven { .. } => {}
    }
}

/// What came of it, and how it is looked at.
fn outcome_ui(ui: &mut egui::Ui, p: &Planned, state: &mut LatheState, ask: &mut Vec<Do>) {
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Machining time"));
        ui.strong(super::gview::duration(p.seconds));
    });
    if let Some((thick, z, x, round)) = p.setups.last().map(|s| s.most_left()) {
        let near = |v: f64| num((v * 100.0).round() / 100.0);
        ui.label(match round {
            _ if thick <= 0.02 => tr("Nothing is left on the part").to_string(),
            None => tf!(
                "Left on the part at the end: {} mm at the thickest, at Z{} (X{})",
                near(thick),
                near(z),
                near(x)
            ),
            Some(c) => tf!(
                "Left on the part at the end: {} mm at the thickest, at Z{} (X{}, C{})",
                near(thick),
                near(z),
                near(x),
                num(c.round() % 360.0)
            ),
        });
    }
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Show"));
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
            if ui.add(slider).changed() {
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
                egui::Slider::new(&mut state.speed, 1.0..=200.0)
                    .logarithmic(true)
                    .suffix("×"),
            );
        });
    }
}

/// The machine and the controller.
fn machine_ui(ui: &mut egui::Ui, job: &mut Job) {
    if !crate::ui::section(ui, tr("Machine")) {
        return;
    }
    egui::Grid::new("lathe_machine")
        .num_columns(2)
        .show(ui, |ui| {
            let m = &mut job.machine;
            value(
                ui,
                tr("Fastest spindle (rpm)"),
                &mut m.most,
                50.0,
                [10.0, 50_000.0],
            );
            value(
                ui,
                tr("Motor of the spindle (kW)"),
                &mut job.cutting.power,
                0.05,
                [0.0, 500.0],
            );
            value(
                ui,
                tr("Rapid moves (mm/min)"),
                &mut m.rapid,
                100.0,
                [100.0, 1e5],
            );
            value(ui, tr("Tool change (s)"), &mut m.change, 0.5, [0.0, 600.0]);
            value(
                ui,
                tr("Chuck diameter (mm)"),
                &mut m.chuck,
                5.0,
                [0.0, 2000.0],
            );
            value(ui, tr("Clearance (mm)"), &mut m.clear, 0.1, [0.1, 20.0]);
            ui.label("");
            let mut has = m.driven.is_some();
            if ui
                .checkbox(&mut has, tr("Driven tools"))
                .on_hover_text(tr("Mills, drills and taps that turn in the turret, and a spindle held at an angle or turned as the C axis"))
                .changed()
            {
                m.driven = has.then(Driven::default);
            }
            ui.end_row();
            if let Some(d) = &mut m.driven {
                value(
                    ui,
                    tr("Their fastest (rpm)"),
                    &mut d.most,
                    50.0,
                    [10.0, 100_000.0],
                );
                crate::ui::named(ui, tr("Y axis to each side (mm)"))
                    .on_hover_text(tr("How far the turret goes off the middle; 0: it has no Y axis"));
                ui.add(egui::DragValue::new(&mut d.y).speed(0.5).range(0.0..=1000.0));
                ui.end_row();
            }
            ui.label(tr("Controller"));
            let chosen = job.output.chosen();
            let name = match &chosen {
                Chosen::Known(d) => tr(d.name()).to_string(),
                Chosen::Own(c) => c.name.clone(),
            };
            if let Some(c) =
                super::controllers::controller_list(ui, "lathe_post", &name, Machine::Lathe)
            {
                job.output.take(&c);
            }
            ui.end_row();
            let numbered = (chosen.post())
                .map(|p| p.style().numbered())
                .unwrap_or_default();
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
                ui.label(tr("Program number"));
                ui.add(egui::DragValue::new(&mut job.output.program).range(1..=9999));
                ui.end_row();
            }
        });
    ui.weak(tr("The programs were only simulated. X is a diameter, Z0 the finished face; the tools' offsets are measured to the corner their nose would have were it sharp. Try a program above the work first."));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn operations_and_tools_have_their_turkish_names() {
        let keys = crate::i18n::known();
        for w in usual() {
            for name in [Some(w.label()), w.takes().map(|t| t.label())] {
                assert!(
                    name.is_none_or(|n| keys.contains(n)),
                    "no Turkish for {name:?}"
                );
            }
        }
        for w in [Way::Front, Way::Side { at: Vec::new() }] {
            assert!(keys.contains(w.label()), "no Turkish for {}", w.label());
        }
    }
}
