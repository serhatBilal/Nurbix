//! CAM ▸ Wire cutting: the window of the project's wire cutting job (see [`crate::wire_job`]):
//! the outlines the wire cuts out of the bodies, its passes, the way it goes looked at move by
//! move, and the program of it all.

use super::NurbixApp;
use crate::gpu::LineVertex;
use crate::i18n::{tf, tr, tr_said};
use crate::job::SIDES;
use crate::job_show::{tone, Solid};
use crate::model::refresh_cache;
use crate::tooling::num;
use crate::wire_job::{plan, usual, Input, Job, Made, Pass, Planned, Stage, Zero};
use crate::wire_show::{scene, Player};
use eframe::egui::{self, Color32, RichText};
use nurbix_brep::Surface;
use nurbix_mesh::control::Part as Text;
use nurbix_mesh::post::Machine;
use std::sync::Arc;

/// A job worked out: the job and the bodies as they were, the outcome or why there is none.
pub struct Outcome {
    job: Job,
    bodies: Vec<(u64, u64)>,
    planned: Result<Arc<Planned>, String>,
}

/// The window's state.
#[derive(Default)]
pub struct WireState {
    pub open: bool,
    line: Option<usize>,
    outcome: Option<Outcome>,
    /// What was last set out to be worked out: a job that was stopped is not begun again by
    /// itself.
    tried: Option<(Job, Vec<(u64, u64)>)>,
    player: Option<Player>,
    playing: bool,
    speed: f64,
    solid: Option<Solid>,
    lines: Vec<LineVertex>,
    drawn: bool,
    /// The job as the last undo step left it.
    pub rest: Option<Job>,
}

enum Do {
    Save,
    Parts(bool),
    Face,
    Middle,
    Play,
    Close,
}

fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn side_name(toward: [f64; 3]) -> String {
    let near = |d: &[f64; 3]| (0..3).all(|k| (d[k] - toward[k]).abs() < 1e-9);
    match SIDES.iter().find(|(_, d)| near(d)) {
        Some((n, _)) => tr(n).to_string(),
        None => format!("({:.3}, {:.3}, {:.3})", toward[0], toward[1], toward[2]),
    }
}

/// The program's X for a wire that comes from `toward`: along the world's where that can be.
fn x_for(toward: [f64; 3]) -> [f64; 3] {
    match toward[0].abs() < 0.9 {
        true => [1.0, 0.0, 0.0],
        false => [0.0, 1.0, 0.0],
    }
}

fn value(
    ui: &mut egui::Ui,
    label: &str,
    v: &mut f64,
    speed: f64,
    range: [f64; 2],
) -> egui::Response {
    crate::ui::named(ui, label);
    let r = ui.add(
        egui::DragValue::new(v)
            .speed(speed)
            .range(range[0]..=range[1])
            .max_decimals(4),
    );
    ui.end_row();
    r
}

impl NurbixApp {
    /// The window opened; a project without such a job gets one of the bodies picked.
    pub(super) fn open_erode(&mut self) {
        self.jobs.open = false;
        self.lathe.open = false;
        self.erode.open = true;
        self.erode.speed = self.erode.speed.max(200.0);
        if self.settings.wire_cutting.is_none() {
            self.settings.wire_cutting = Some(Job {
                parts: self.picked_bodies(),
                ..Job::default()
            });
        }
        self.erode.drawn = false;
        self.upload_pending = true;
    }

    /// For screenshots: a job worked out, and what `name` asks for shown.
    pub(super) fn erode_demo(&mut self, name: &str) {
        self.settings.wire_cutting = None;
        self.open_erode();
        if let (true, Some(job)) = (name == "wire-lean", &mut self.settings.wire_cutting) {
            job.output.controller = nurbix_mesh::post::Dialect::Accutex.key().into();
        }
        self.erode_work();
        self.erode.line = matches!(name, "wire-line" | "wire-lean").then_some(0);
        if name == "wire-play" {
            self.erode_do(Do::Play);
            self.erode.playing = false;
            if let Some(p) = &mut self.erode.player {
                p.go(0.3 * p.total);
            }
        }
        self.erode.drawn = false;
    }

    /// The outcome, where it is still that of the job and the bodies.
    fn erode_now(&self) -> Option<&Outcome> {
        self.erode.outcome.as_ref().filter(|o| {
            let ids: Vec<u64> = o.bodies.iter().map(|b| b.0).collect();
            self.settings.wire_cutting.as_ref() == Some(&o.job)
                && self.erode_bodies(&o.job) == ids
                && self.state_of(&ids) == o.bodies
        })
    }

    /// The bodies the job is about.
    fn erode_bodies(&self, job: &Job) -> Vec<u64> {
        let asked = |b: &&crate::model::Body| match job.parts.is_empty() {
            true => b.visible,
            false => job.parts.contains(&b.id),
        };
        self.bodies.iter().filter(asked).map(|b| b.id).collect()
    }

    /// The outlines found and cut in the background.
    fn erode_work(&mut self) {
        self.when_built(Self::erode_work_built);
    }

    fn erode_work_built(&mut self) {
        let Some(job) = self.settings.wire_cutting.clone() else {
            return;
        };
        refresh_cache(&self.bodies, &mut self.cache);
        let ids = self.erode_bodies(&job);
        let bodies = self.state_of(&ids);
        // (the outlines themselves are found again only where something of them changed)
        let old = self.erode.outcome.as_ref().filter(|o| o.bodies == bodies);
        let old = old.and_then(|o| Some(o.planned.as_ref().ok()?.stage.clone()));
        let old: Option<Arc<Stage>> = old.filter(|s| s.fits(&job));
        let input = match Input::of(&job, &self.bodies, &self.cache) {
            Ok(i) => i,
            Err(e) => return self.erode_take(job, bodies, Err(e)),
        };
        self.run_task(tr("Wire cutting").into(), &ids, move || {
            let made = plan(&job, &input, old);
            Box::new(move |app: &mut Self| {
                // (changed meanwhile: worked out again)
                if app.settings.wire_cutting.as_ref() == Some(&job) {
                    app.erode_take(job, bodies, made);
                }
            })
        });
    }

    fn erode_take(
        &mut self,
        job: Job,
        bodies: Vec<(u64, u64)>,
        made: Result<(Job, Planned), String>,
    ) {
        let (job, planned) = match made {
            Ok((j, p)) => (j, Ok(Arc::new(p))),
            Err(e) => (job, Err(e)),
        };
        // (what it was filled up with is no step of the user's)
        if self.erode.rest == self.settings.wire_cutting {
            self.erode.rest = Some(job.clone());
        }
        self.settings.wire_cutting = Some(job.clone());
        self.erode.outcome = Some(Outcome {
            job,
            bodies,
            planned,
        });
        (self.erode.player, self.erode.playing, self.erode.drawn) = (None, false, false);
        self.upload_pending = true;
    }

    fn erode_planned(&self) -> Option<Arc<Planned>> {
        self.erode_now()?.planned.as_ref().ok().cloned()
    }

    fn erode_do(&mut self, what: Do) {
        let Some(mut job) = self.settings.wire_cutting.clone() else {
            return;
        };
        match what {
            Do::Save => return self.erode_save(),
            Do::Play => return self.erode_play(),
            Do::Close => {
                self.erode.open = false;
                (self.erode.player, self.erode.playing) = (None, false);
                self.upload_pending = true;
                return;
            }
            Do::Parts(all) => {
                let picked = self.picked_bodies();
                if !all && picked.is_empty() {
                    self.status = tr("Select a body first").into();
                    return;
                }
                job.parts = if all { Vec::new() } else { picked };
            }
            Do::Face | Do::Middle => {
                let found = self.selected_face.and_then(|(id, k)| {
                    let b = self.bodies.iter().find(|b| b.id == id)?;
                    let f = self.cache.get(id)?.part.as_ref()?.faces.get(k)?;
                    Some((b.world_xform(), f.clone()))
                });
                let of = |v: nurbix_nurbs::Vec3| [v.x, v.y, v.z];
                match (what, found.as_ref().map(|(x, f)| (x, f, &f.surface))) {
                    (Do::Face, Some((x, f, Surface::Plane(p)))) => {
                        let n = x.dir(p.z) * if f.same_sense { 1.0 } else { -1.0 };
                        job.toward = of(n / n.length());
                        job.x = x_for(job.toward);
                    }
                    (
                        Do::Middle,
                        Some((x, _, Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. })),
                    ) => {
                        job.zero = Zero::Point {
                            p: of(x.point(frame.o)),
                        };
                    }
                    (Do::Face, _) => {
                        self.status = tr("Pick a flat face in the view first").into();
                        return;
                    }
                    _ => {
                        self.status = tr("Pick a round face in the view first").into();
                        return;
                    }
                }
            }
        }
        self.settings.wire_cutting = Some(job);
        self.dirty = true;
    }

    fn erode_save(&mut self) {
        let Some(p) = self.erode_planned() else {
            return;
        };
        let Some(job) = &self.settings.wire_cutting else {
            return;
        };
        let style = match job.style() {
            Ok(s) => s,
            Err(e) => {
                self.status = tr_said(&e);
                return;
            }
        };
        let Some(path) = super::cam::gcode_dialog("wire", &style.extension) else {
            return;
        };
        self.status = match crate::wire_job::write_file(&p, &path) {
            Ok(said) => said,
            Err(e) => tr_said(&e),
        };
    }

    fn erode_play(&mut self) {
        if let Some(p) = &mut self.erode.player {
            let done = p.at >= p.total;
            self.erode.playing = !self.erode.playing || done;
            if done {
                p.go(0.0);
            }
            return;
        }
        let (Some(p), Some(job)) = (self.erode_planned(), &self.settings.wire_cutting) else {
            return;
        };
        self.erode.player = Player::new(job, &p);
        self.erode.playing = self.erode.player.is_some();
        if let (Some(play), Some(k)) = (&mut self.erode.player, self.erode.line) {
            if let Some(t) = play.begins(k) {
                play.go(t);
            }
        }
        self.erode.drawn = false;
    }

    /// The job worked out again where it changed, the player moved on, and what is drawn of it
    /// brought up to date.
    pub(super) fn erode_tick(&mut self, ctx: &egui::Context) {
        if !self.erode.open {
            return;
        }
        // (not while a value is being dragged)
        let still = !ctx.input(|i| i.pointer.any_down());
        let ready = still && self.work.idle() && self.cache.missing(&self.bodies).is_empty();
        if let (true, None, Some(job)) = (ready, self.erode_now(), &self.settings.wire_cutting) {
            let now = (job.clone(), self.state_of(&self.erode_bodies(job)));
            if self.erode.tried.as_ref() != Some(&now) {
                self.erode.tried = Some(now);
                self.erode_work();
            }
        }
        if self.erode.playing {
            if let Some(p) = &mut self.erode.player {
                let dt = ctx.input(|i| i.stable_dt).min(0.1) as f64;
                p.go(p.at + dt * self.erode.speed);
                self.erode.playing = p.at < p.total;
                self.erode.drawn = false;
                ctx.request_repaint();
            }
        }
        if self.erode.drawn {
            return;
        }
        self.erode.drawn = true;
        (self.erode.solid, self.erode.lines) = (None, Vec::new());
        self.upload_pending = true;
        let Some(o) = &self.erode.outcome else { return };
        let Ok(p) = &o.planned else { return };
        let (solid, lines) = scene(&o.job, p, self.erode.line, self.erode.player.as_ref());
        (self.erode.solid, self.erode.lines) = (Some(solid), lines);
    }

    /// What of the job goes into the scene, the bodies staying there.
    pub(super) fn erode_drawn(&self) -> Option<(Option<&Solid>, &[LineVertex], bool)> {
        self.erode
            .open
            .then(|| (self.erode.solid.as_ref(), &self.erode.lines[..], true))
    }

    pub(super) fn erode_ui(&mut self, ctx: &egui::Context) {
        if !self.erode.open {
            return;
        }
        let Some(mut job) = self.settings.wire_cutting.clone() else {
            // (the project was changed for another one)
            self.erode.open = false;
            return;
        };
        let before = job.clone();
        let names: Vec<String> = (job.parts.iter())
            .filter_map(|id| self.bodies.iter().find(|b| b.id == *id))
            .map(|b| b.name.clone())
            .collect();
        // what was found last stays in sight while it is worked out again
        let fresh = self.erode_now().is_some();
        let shown = (self.erode.outcome.as_ref())
            .filter(|o| fresh || o.job.lines.len() == job.lines.len())
            .map(|o| o.planned.clone());
        let stopped = !fresh && self.work.idle() && self.erode.tried.is_some();
        let mut ask: Vec<Do> = Vec::new();
        let state = &mut self.erode;
        crate::ui::task_window(tr("Wire cutting")).show(ctx, |ui| {
            work_ui(ui, &mut job, &names, &mut ask);
            passes_ui(ui, &mut job);
            ui.separator();
            match &shown {
                Some(Ok(p)) => outlines_ui(ui, &mut job, p, state, &mut ask),
                Some(Err(e)) => {
                    let colours = crate::ui::palette(ui.ctx());
                    ui.add(egui::Label::new(RichText::new(tr_said(e)).color(colours.warn)).wrap());
                }
                None => {
                    ui.weak(tr("The outlines are being found…"));
                }
            }
            if stopped && ui.button(tr("Work out")).clicked() {
                state.tried = None;
            }
            ui.separator();
            machine_ui(ui, &mut job);
            ui.horizontal_wrapped(|ui| {
                let ready = match &shown {
                    Some(Ok(p)) if fresh => p.program.as_ref().err().cloned(),
                    _ => Some(String::new()),
                };
                let b = ui.add_enabled(ready.is_none(), egui::Button::new(tr("Save G-code…")));
                let b = match ready.filter(|e| !e.is_empty()) {
                    Some(e) => b.on_disabled_hover_text(tr_said(&e)),
                    None => b,
                };
                if b.clicked() {
                    ask.push(Do::Save);
                }
                if ui.button(tr("Close")).clicked() {
                    ask.push(Do::Close);
                }
            });
        });
        if job != before {
            self.settings.wire_cutting = Some(job);
            self.dirty = true;
        }
        for a in ask {
            self.erode_do(a);
        }
    }
}

/// The bodies, the way the wire goes through them, and the program's zero.
fn work_ui(ui: &mut egui::Ui, job: &mut Job, names: &[String], ask: &mut Vec<Do>) {
    if !crate::ui::section(ui, tr("Work")) {
        return;
    }
    // (a row that wraps does not go into a grid)
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Bodies"));
        match names.is_empty() {
            true => ui.strong(tr("all that are visible")),
            false => ui.strong(names.join(", ")),
        };
        if ui.small_button(tr("The selected ones")).clicked() {
            ask.push(Do::Parts(false));
        }
        if !job.parts.is_empty() && ui.small_button(tr("All")).clicked() {
            ask.push(Do::Parts(true));
        }
    });
    egui::Grid::new("wire_work").num_columns(2).show(ui, |ui| {
        crate::ui::named(ui, tr("Looked at from")).on_hover_text(tr(
            "The side the upper guide is on: the wire runs from there through the work",
        ));
        crate::ui::list(ui, "wire_side", 170.0)
            .selected_text(side_name(job.toward))
            .show_ui(ui, |ui| {
                for (name, toward) in SIDES {
                    if ui
                        .selectable_label(job.toward == toward, tr(name))
                        .clicked()
                    {
                        (job.toward, job.x) = (toward, x_for(toward));
                    }
                }
                if ui
                    .selectable_label(false, tr("The picked face"))
                    .on_hover_text(tr("Square to the flat face picked in the view"))
                    .clicked()
                {
                    ask.push(Do::Face);
                }
            });
        ui.end_row();
        ui.label(tr("Zero"));
        let now = match job.zero {
            Zero::Corner => tr("Corner of the part"),
            Zero::Middle => tr("Middle of the part"),
            Zero::Point { .. } => tr("Middle of a round face"),
        };
        crate::ui::list(ui, "wire_zero", 170.0)
            .selected_text(now)
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut job.zero, Zero::Corner, tr("Corner of the part"));
                ui.selectable_value(&mut job.zero, Zero::Middle, tr("Middle of the part"));
                if ui
                    .selectable_label(
                        matches!(job.zero, Zero::Point { .. }),
                        tr("Middle of a round face"),
                    )
                    .on_hover_text(tr("Of the one picked in the view"))
                    .clicked()
                {
                    ask.push(Do::Middle);
                }
            });
        ui.end_row();
    });
}

/// The wire and its passes.
fn passes_ui(ui: &mut egui::Ui, job: &mut Job) {
    if !crate::ui::section(ui, tr("Wire and passes")) {
        return;
    }
    ui.horizontal(|ui| {
        crate::ui::named(ui, tr("Wire diameter (mm)"));
        let was = job.wire;
        ui.add(
            egui::DragValue::new(&mut job.wire)
                .speed(0.01)
                .range(0.02..=0.5)
                .max_decimals(3),
        );
        // (the passes keep their distance from its edge)
        if job.wire != was {
            for p in &mut job.passes {
                p.off = round3((p.off + 0.5 * (job.wire - was)).max(0.5 * job.wire));
            }
        }
    });
    ui.horizontal(|ui| {
        ui.label(tr("Passes"));
        let n = job.passes.len();
        if ui
            .add_enabled(n > 1, egui::Button::new("−").small())
            .clicked()
        {
            job.passes.pop();
        }
        ui.strong(n.to_string());
        if ui
            .add_enabled(n < 8, egui::Button::new("+").small())
            .clicked()
        {
            let last = job.passes.last().copied();
            let least = last.map_or(0.5 * job.wire, |p| p.off);
            let new = Pass {
                off: round3((least - 0.005).max(0.5 * job.wire)),
                data: n as u32 + 1,
                register: n as u32 + 1,
                rate: last.map_or(200.0, |p| p.rate),
            };
            job.passes.push(new);
        }
        if ui
            .small_button(tr("As usual"))
            .on_hover_text(tr(
                "Distances to begin with; the tables of the machine go before them",
            ))
            .clicked()
        {
            job.passes = usual(job.passes.len(), job.wire);
        }
    });
    egui::Grid::new("wire_passes")
        .num_columns(5)
        .spacing(egui::vec2(8.0, 4.0))
        .striped(true)
        .show(ui, |ui| {
            ui.label("");
            let head = |ui: &mut egui::Ui, name: &str, help: &str| {
                ui.weak(tr(name)).on_hover_text(tr(help));
            };
            head(
                ui,
                "Off (mm)",
                "How far the wire's middle keeps off the finished wall: half the wire, its spark and what the later passes take",
            );
            head(
                ui,
                "Data",
                "The number of the pass's cutting data in the machine's tables",
            );
            head(
                ui,
                "Offset",
                "The number under which the control has the distance",
            );
            head(
                ui,
                "mm²/min",
                "How much wall it cuts in a minute: only the time is worked out from it",
            );
            ui.end_row();
            let least = 0.5 * job.wire;
            for (k, p) in job.passes.iter_mut().enumerate() {
                ui.label(format!("{}", k + 1));
                ui.add(
                    egui::DragValue::new(&mut p.off)
                        .speed(0.001)
                        .range(least..=5.0)
                        .max_decimals(4),
                );
                ui.add(egui::DragValue::new(&mut p.data).range(0..=9999));
                ui.add(egui::DragValue::new(&mut p.register).range(0..=999));
                ui.add(
                    egui::DragValue::new(&mut p.rate)
                        .speed(1.0)
                        .range(0.1..=2000.0)
                        .max_decimals(1),
                );
                ui.end_row();
            }
        });
    ui.checkbox(&mut job.compensate, tr("The control keeps the distance (G41/G42)"))
        .on_hover_text(tr("The program has the outline itself and the control adds the distance from its table. Without it the program has the wire's own way"));
    egui::Grid::new("wire_more").num_columns(2).show(ui, |ui| {
        let r = value(
            ui,
            tr("Cut past the beginning (mm)"),
            &mut job.over,
            0.05,
            [0.0, 10.0],
        );
        r.on_hover_text(tr(
            "So that no burr stays where a closed outline begins and ends",
        ));
        let r = value(
            ui,
            tr("Start holes outside lie off by (mm)"),
            &mut job.away,
            0.1,
            [0.2, 100.0],
        );
        r.on_hover_text(tr(
            "How far off the part the wire starts an outline cut from outside",
        ));
    });
}

/// How the walls of an outline stand.
fn lean_of(p: &Planned, m: &Made) -> Option<String> {
    let ring = &p.stage.rings[m.ring].1;
    match (ring.leans(), &m.cut) {
        (false, _) => None,
        (true, Ok(c)) => Some(format!("{:.1}°", c.lean.to_degrees())),
        (true, Err(_)) => Some(tr("leans").to_string()),
    }
}

/// The outlines found, the one picked with its start hole, entry and tab, the time and the
/// player.
fn outlines_ui(
    ui: &mut egui::Ui,
    job: &mut Job,
    p: &Arc<Planned>,
    state: &mut WireState,
    ask: &mut Vec<Do>,
) {
    let colours = crate::ui::palette(ui.ctx());
    if crate::ui::section(ui, tr("Outlines")) {
        ui.weak(tf!(
            "{} found, the work {} mm high",
            p.lines.len(),
            num(round3(p.stage.high))
        ));
        let mut moved = None;
        let n = p.lines.len();
        for (k, m) in p.lines.iter().enumerate() {
            let Some(line) = job.lines.get_mut(m.line) else {
                continue;
            };
            ui.horizontal(|ui| {
                ui.checkbox(&mut line.on, "");
                let c = tone(k).map(|v| (v * 255.0) as u8);
                ui.colored_label(Color32::from_rgb(c[0], c[1], c[2]), "■");
                let mut text = m.title.clone();
                if let Some(l) = lean_of(p, m) {
                    text = format!("{text}, {l}");
                }
                let mut text = RichText::new(text);
                if !line.on {
                    text = text.weak();
                } else if !m.sound() {
                    text = text.color(colours.danger);
                }
                let picked = state.line == Some(k);
                let label = egui::Button::selectable(picked, text).truncate();
                let r = ui.add(label);
                let r = match m.trouble() {
                    Some(t) => r.on_hover_text(tr_said(t)),
                    None => r,
                };
                if r.clicked() {
                    state.line = (!picked).then_some(k);
                    match state.player.as_ref().and_then(|p| p.begins(k)) {
                        Some(t) if !picked => state.player.iter_mut().for_each(|p| p.go(t)),
                        _ => {}
                    }
                    state.drawn = false;
                }
            });
            if state.line == Some(k) {
                ui.indent("wire_line", |ui| {
                    line_ui(ui, line, p, m);
                    ui.horizontal(|ui| {
                        if ui
                            .add_enabled(k > 0, egui::Button::new(tr("Earlier")).small())
                            .clicked()
                        {
                            moved = Some((k, k - 1));
                        }
                        if ui
                            .add_enabled(k + 1 < n, egui::Button::new(tr("Later")).small())
                            .clicked()
                        {
                            moved = Some((k, k + 1));
                        }
                    });
                });
            }
        }
        if let Some(w) = p.stage.wrong.first() {
            let said = tf!("Other walls are no outline: {}", tr_said(w));
            ui.add(egui::Label::new(RichText::new(said).small().weak()).wrap());
        }
        if let Some((a, b)) = moved {
            job.lines.swap(p.lines[a].line, p.lines[b].line);
            state.line = Some(b);
        }
    }
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Machining time"));
        ui.strong(super::gview::duration(60.0 * p.minutes));
    });
    if let Err(e) = &p.program {
        ui.add(egui::Label::new(RichText::new(tr_said(e)).color(colours.warn)).wrap());
    }
    ui.horizontal(|ui| {
        if crate::ui::play_button(ui, false, state.playing)
            .on_hover_text(tr("The wire on its way, pass by pass"))
            .clicked()
        {
            ask.push(Do::Play);
        }
        let mut close = false;
        if let Some(play) = &mut state.player {
            let mut t = play.at;
            let slider = egui::Slider::new(&mut t, 0.0..=play.total).show_value(false);
            if ui.add(slider).changed() {
                play.go(t);
                (state.playing, state.drawn) = (false, false);
            }
            ui.label(super::gview::duration(play.at));
            close = ui.small_button("×").on_hover_text(tr("Close")).clicked();
        }
        if close {
            (state.player, state.playing, state.drawn) = (None, false, false);
        }
    });
    if let Some(play) = &state.player {
        if let Some((k, pass)) = play.doing() {
            ui.weak(tf!("{}, pass {}", p.lines[k].title, pass + 1));
        }
        ui.horizontal(|ui| {
            ui.label(tr("Speed"));
            ui.add(
                egui::Slider::new(&mut state.speed, 10.0..=5000.0)
                    .logarithmic(true)
                    .suffix("×"),
            );
        });
    }
}

/// One outline: its start hole, where the wire enters its wall, and its tab.
fn line_ui(ui: &mut egui::Ui, line: &mut crate::wire_job::Line, p: &Planned, m: &Made) {
    let colours = crate::ui::palette(ui.ctx());
    let ring = &p.stage.rings[m.ring].1;
    if let Some(t) = m.trouble() {
        ui.add(egui::Label::new(RichText::new(tr_said(t)).small().color(colours.danger)).wrap());
    }
    for n in &m.notes {
        ui.add(egui::Label::new(RichText::new(n).small().weak()).wrap());
    }
    let round = ring.length();
    egui::Grid::new("wire_line").num_columns(2).show(ui, |ui| {
        ui.label(tr("Way round"));
        ui.label(format!("{} mm", num(round3(round))));
        ui.end_row();
        crate::ui::named(ui, tr("Start hole"))
            .on_hover_text(tr("Where the wire is threaded, in the program's X and Y"));
        ui.horizontal(|ui| {
            let mut at = m.start.map(round3);
            let was = at;
            for (k, name) in ["X ", "Y "].into_iter().enumerate() {
                ui.add(
                    egui::DragValue::new(&mut at[k])
                        .speed(0.1)
                        .prefix(name)
                        .max_decimals(3),
                );
            }
            if at != was {
                line.start = Some(at);
            }
            if line.start.is_some() && ui.small_button(tr("By itself")).clicked() {
                line.start = None;
            }
        });
        ui.end_row();
        crate::ui::named(ui, tr("Entered at"))
            .on_hover_text(tr("How far along the outline the wire comes to its wall"));
        ui.horizontal(|ui| {
            let mut at = round3(m.entry * round);
            let was = at;
            ui.add(
                egui::DragValue::new(&mut at)
                    .speed(0.01 * round)
                    .range(0.0..=round)
                    .suffix(" mm")
                    .max_decimals(2),
            );
            if at != was {
                line.entry = Some(at / round);
            }
            if line.entry.is_some() && ui.small_button(tr("By itself")).clicked() {
                line.entry = None;
            }
        });
        ui.end_row();
        crate::ui::named(ui, tr("Tab (mm)")).on_hover_text(tr("So much is left standing until every pass is done: what hangs on it cannot fall. It is cut last, in all passes"));
        ui.horizontal(|ui| {
            let mut tab = m.tab;
            ui.add(
                egui::DragValue::new(&mut tab)
                    .speed(0.1)
                    .range(0.0..=0.5 * round)
                    .max_decimals(2),
            );
            if tab != m.tab {
                line.tab = Some(tab);
            }
            if line.tab.is_some() && ui.small_button(tr("By itself")).clicked() {
                line.tab = None;
            }
        });
        ui.end_row();
    });
}

/// The machine and its control.
fn machine_ui(ui: &mut egui::Ui, job: &mut Job) {
    if !crate::ui::section(ui, tr("Machine")) {
        return;
    }
    egui::Grid::new("wire_machine")
        .num_columns(2)
        .show(ui, |ui| {
            ui.label(tr("Controller"));
            let chosen = job.output.chosen();
            let name = match &chosen {
                crate::controls::Chosen::Own(c) => c.name.clone(),
                crate::controls::Chosen::Known(d) => tr(d.name()).to_string(),
            };
            if let Some(c) =
                super::controllers::controller_list(ui, "wire_post", &name, Machine::Wire)
            {
                job.output.take(&c);
            }
            ui.end_row();
            ui.label("");
            ui.vertical(|ui| {
                ui.checkbox(&mut job.output.line_numbers, tr("Line numbers"));
                if let Ok(s) = job.style() {
                    let text = match (s.empty(Text::WireLean), s.empty(Text::TaperLeft)) {
                        (false, _) => tr("Walls that lean: told both outlines"),
                        (true, false) => tr("Walls that lean: told one angle for each outline"),
                        (true, true) => tr("Upright walls only"),
                    };
                    ui.weak(text);
                }
            });
            ui.end_row();
            crate::ui::named(ui, tr("Program number"));
            ui.add(egui::DragValue::new(&mut job.output.program).range(1..=99_999_999));
            ui.end_row();
            value(
                ui,
                tr("The work lies over the table by (mm)"),
                &mut job.table,
                0.1,
                [-500.0, 500.0],
            );
        });
}
