//! CAM ▸ Controllers: how programs are written for a machine, changed text by text. On the left
//! the parts of a control, in the middle the one being changed with the words it may use, on the
//! right a program as the control writes it, with the lines of that part standing out.

use super::NurbixApp;
use crate::controls::{self, Chosen, Own};
use crate::i18n::{tf, tr, tr_said};
use eframe::egui::{self, vec2, Align, Color32, RichText, Sense};
use nurbix_mesh::control::{checked, standard, Control, Kind, Part, Style, Trouble};
use nurbix_mesh::post::{Dialect, Machine, Post};
use std::path::PathBuf;
use std::sync::Arc;

/// One being changed.
struct Edited {
    control: Control,
    /// Its file in the library, and what stands there.
    kept: Option<(PathBuf, Control)>,
}

impl Edited {
    fn changed(&self) -> bool {
        self.kept.as_ref().is_none_or(|k| k.1 != self.control)
    }
}

/// What the control writes.
struct Shown {
    of: (Control, Part, bool),
    lines: Vec<String>,
    /// Those of the part being changed.
    marks: Vec<bool>,
    /// How far the tool goes astray where the sample is read back.
    astray: Option<f64>,
    wrong: Vec<Trouble>,
    /// Why nothing of the job is shown.
    why: Option<String>,
}

#[derive(Default)]
pub(super) struct Controllers {
    pub open: bool,
    list: Vec<Edited>,
    at: usize,
    part: Option<Part>,
    /// The machining job's program, not the sample.
    job: bool,
    shown: Option<Shown>,
    /// The line of the program to be brought into view.
    look: bool,
    /// Throwing one away was asked for.
    sure: bool,
}

/// What writes a sample: by a style, with the lines marked that a part's text wrote.
type Sample = fn(&Arc<Style>, Part, &Post) -> Result<(String, Vec<bool>), String>;

/// The parts as they are listed.
type Group = (&'static str, &'static [Part]);

/// Those of a machine with a wire.
const WIRE: [Group; 5] = [
    (
        "Program",
        &[
            Part::WireBegin,
            Part::WireHeights,
            Part::WireEnd,
            Part::Offsets,
            Part::Stop,
        ],
    ),
    (
        "Threading the wire",
        &[Part::WireStart, Part::Thread, Part::CutWire],
    ),
    (
        "Passes",
        &[
            Part::FirstPass,
            Part::NextPass,
            Part::WireLeft,
            Part::WireRight,
            Part::WireOn,
        ],
    ),
    (
        "Moves and arcs",
        &[
            Part::WireLine,
            Part::WireCw,
            Part::WireCcw,
            Part::Arcs,
            Part::Repeat,
        ],
    ),
    (
        "Walls that lean",
        &[
            Part::TaperLeft,
            Part::TaperRight,
            Part::TaperOff,
            Part::WireLean,
            Part::LeanLeft,
            Part::LeanRight,
        ],
    ),
];

/// Those of a lathe.
const TURN: [Group; 6] = [
    (
        "Program",
        &[
            Part::TurnBegin,
            Part::TurnEnd,
            Part::TurnNext,
            Part::Offsets,
            Part::Stop,
        ],
    ),
    (
        "Tool and spindle",
        &[
            Part::TurnFirst,
            Part::TurnTool,
            Part::Home,
            Part::TurnSurface,
            Part::TurnSpin,
            Part::SpindleOff,
            Part::CoolantOn,
            Part::CoolantOff,
        ],
    ),
    (
        "Moves and arcs",
        &[
            Part::TurnRapid,
            Part::TurnLine,
            Part::TurnCw,
            Part::TurnCcw,
            Part::Arcs,
            Part::Repeat,
            Part::Dwell,
        ],
    ),
    ("Threads", &[Part::TurnThread]),
    (
        "Driven tools",
        &[
            Part::LiveOn,
            Part::LiveOff,
            Part::LiveSpin,
            Part::LiveStop,
            Part::Clamp,
            Part::Unclamp,
            Part::LiveRapid,
            Part::LiveLine,
            Part::TapFront,
            Part::TapSide,
        ],
    ),
    (
        "Driven tools: on the side and across the front",
        &[
            Part::SideOn,
            Part::SideOff,
            Part::LiveCw,
            Part::LiveCcw,
            Part::PolarOn,
            Part::PolarOff,
            Part::PolarX,
            Part::PolarRapid,
            Part::PolarLine,
            Part::PolarCw,
            Part::PolarCcw,
        ],
    ),
];

/// How numbers, comments and files are written, whatever the machine.
const WRITING: [Group; 3] = [
    (
        "Numbers and words",
        &[Part::Decimals, Part::Point, Part::Sign, Part::Spaces],
    ),
    ("Comments", &[Part::Comment, Part::Letters, Part::Longest]),
    (
        "File and line numbers",
        &[
            Part::Extension,
            Part::LineEnds,
            Part::Numbers,
            Part::Number,
            Part::From,
            Part::Step,
            Part::Last,
        ],
    ),
];

/// The groups of a control's parts.
fn groups(c: &Control) -> Vec<Group> {
    match c.base.machine() {
        Machine::Mill => GROUPS.iter().chain(&WRITING).copied().collect(),
        Machine::Wire => WIRE.iter().chain(&WRITING).copied().collect(),
        Machine::Lathe => TURN.iter().chain(&WRITING).copied().collect(),
    }
}

/// The part shown first.
fn first(c: &Control) -> Part {
    match c.base.machine() {
        Machine::Mill => Part::Begin,
        Machine::Wire => Part::WireBegin,
        Machine::Lathe => Part::TurnBegin,
    }
}

const GROUPS: [Group; 6] = [
    (
        "Program",
        &[
            Part::Begin,
            Part::End,
            Part::Side,
            Part::Offsets,
            Part::Stop,
        ],
    ),
    (
        "Tool and spindle",
        &[
            Part::FirstTool,
            Part::Tool,
            Part::Length,
            Part::Home,
            Part::SpindleOn,
            Part::SpindleOff,
            Part::Still,
            Part::LaserOn,
            Part::CoolantOn,
            Part::CoolantOff,
        ],
    ),
    (
        "Moves and arcs",
        &[
            Part::Rapid,
            Part::Line,
            Part::ArcCw,
            Part::ArcCcw,
            Part::Arcs,
            Part::Repeat,
            Part::Dwell,
            Part::Probe,
        ],
    ),
    (
        "Measuring",
        &[
            Part::ProbeOn,
            Part::ProbeOff,
            Part::FindTop,
            Part::FindSide,
            Part::FindWall,
            Part::FindGroove,
            Part::FindBoss,
            Part::FindHole,
        ],
    ),
    (
        "Holes",
        &[
            Part::Drill,
            Part::DrillDwell,
            Part::DrillPeck,
            Part::Tap,
            Part::TapOver,
            Part::Bore,
            Part::NextHole,
            Part::EndCycle,
        ],
    ),
    (
        "Rotary axes",
        &[Part::TipOn, Part::TipOff, Part::Inverse, Part::ByMinute],
    ),
];

/// So many moves of a job are shown.
const MOVES: usize = 4000;

fn asked_for() -> egui::Id {
    egui::Id::unique("open-controllers")
}

/// The controls to choose from: those Nurbix knows, one's own, and the way to this window.
pub(super) fn controller_list(
    ui: &mut egui::Ui,
    id: &str,
    now: &str,
    machine: Machine,
) -> Option<Chosen> {
    let mut picked = None;
    crate::ui::list(ui, id, 170.0)
        .selected_text(now)
        .show_ui(ui, |ui| {
            for d in Dialect::every().filter(|d| d.machine() == machine) {
                let name = tr(d.name());
                if ui.selectable_label(name == now, name).clicked() {
                    picked = Some(Chosen::Known(d));
                }
            }
            ui.separator();
            let all = controls::all();
            for o in all.iter().filter(|o| o.control.base.machine() == machine) {
                let c = &o.control;
                let sound = c.style().is_ok();
                let label = egui::Button::selectable(c.name == now, c.name.as_str());
                let r = ui
                    .add_enabled(sound, label)
                    .on_hover_text(tf!("like {}", tr(c.base.name())))
                    .on_disabled_hover_text(tr("Something is wrong in it: see CAM ▸ Controllers"));
                if r.clicked() {
                    picked = Some(Chosen::Own(c.clone()));
                }
            }
            if ui.button(tr("Your own controllers…")).clicked() {
                ui.ctx().data_mut(|d| d.insert_temp(asked_for(), true));
            }
        });
    picked
}

/// The name a control goes by in lists.
pub(super) fn name_of(post: &Post) -> String {
    match &post.control {
        Some(s) => s.name.clone(),
        None => tr(post.dialect.name()).to_string(),
    }
}

/// A name like `name` that none of `taken` has.
fn free_name(name: &str, list: &[Edited]) -> String {
    let taken = |n: &str| list.iter().any(|e| e.control.name.eq_ignore_ascii_case(n));
    (1..)
        .map(|k| match k {
            1 => name.to_string(),
            _ => format!("{name} {k}"),
        })
        .find(|n| !taken(n))
        .unwrap_or_default()
}

impl NurbixApp {
    pub(super) fn open_controllers(&mut self) {
        let st = &mut self.controllers;
        st.open = true;
        // what is being changed stays; the rest as the library has it
        let library = controls::all();
        st.list.retain(|e| e.changed());
        for Own { path, control } in library.iter() {
            let here = |e: &Edited| e.kept.as_ref().is_some_and(|k| k.0 == *path);
            if !st.list.iter().any(here) {
                st.list.push(Edited {
                    control: control.clone(),
                    kept: Some((path.clone(), control.clone())),
                });
            }
        }
        // and the one the project came with
        if let Some(Chosen::Own(c)) = self.settings.machining.as_ref().map(|j| j.output.chosen()) {
            if !st.list.iter().any(|e| e.control.name == c.name) {
                st.list.push(Edited {
                    control: c,
                    kept: None,
                });
            }
        }
        st.list.sort_by_key(|e| e.control.name.to_lowercase());
        st.at = st.at.min(st.list.len().saturating_sub(1));
        st.shown = None;
    }

    /// A control of one's own begun like one Nurbix knows.
    pub(super) fn new_controller(&mut self, like: Dialect) {
        let st = &mut self.controllers;
        let name = free_name(&tf!("My {}", tr(like.name())), &st.list);
        st.list.push(Edited {
            control: Control::new(&name, like),
            kept: None,
        });
        st.at = st.list.len() - 1;
    }

    /// What is chosen becomes the control of the machining job and of the CAM windows.
    fn use_controller(&mut self, c: &Control) {
        let chosen = Chosen::Own(c.clone());
        match chosen.post() {
            Ok(p) => {
                match chosen.machine() {
                    Machine::Wire => {
                        let job = self.settings.wire_cutting.get_or_insert_default();
                        job.output.take(&chosen);
                    }
                    Machine::Lathe => {
                        let job = self.settings.turning.get_or_insert_default();
                        job.output.take(&chosen);
                    }
                    Machine::Mill => {
                        let post = &mut self.cam.post;
                        (post.dialect, post.control) = (p.dialect, p.control);
                        if let Some(job) = &mut self.settings.machining {
                            job.output.take(&chosen);
                        }
                    }
                }
                self.status = tf!("Programs are now written for {}", c.name);
            }
            Err(e) => self.status = tr_said(&e),
        }
    }

    /// The machining job's program in the control's words, as far as it is shown.
    fn job_in(&self, c: &Control) -> Result<(nurbix_mesh::post::Program, Post), String> {
        let (Some(job), Some(planned)) = (self.settings.machining.as_ref(), self.job_planned())
        else {
            return Err(tr("Work the machining job out first").into());
        };
        let mut job = job.clone();
        job.output.take(&Chosen::Own(c.clone()));
        let post = job.output.post()?;
        let made = crate::job::programs(&job, &planned, tr("Machining job"))?;
        let (_, mut prog) = made.into_iter().next().ok_or("the job has no operations")?;
        prog.moves.truncate(MOVES);
        Ok((prog, post))
    }

    fn show_program(&mut self, of: (Control, Part, bool)) {
        let (control, part, job) = (&of.0, of.1, of.2);
        let mut shown = Shown {
            lines: Vec::new(),
            marks: Vec::new(),
            astray: None,
            wrong: Vec::new(),
            why: None,
            of: of.clone(),
        };
        // (where something is wrong, with that part as the control it is like has it)
        let mut sound = control.clone();
        if let Err(wrong) = control.style() {
            wrong.iter().for_each(|w| sound.reset(w.part));
            shown.wrong = wrong;
        }
        // (no program of these is read back)
        let own = match control.base.machine() {
            Machine::Wire => Some(nurbix_mesh::wire_post::sample as Sample),
            Machine::Lathe => Some(nurbix_mesh::turn_post::sample as Sample),
            Machine::Mill => None,
        };
        if let (Some(sample), Ok(style)) = (own, sound.style()) {
            let post = Post {
                dialect: control.base,
                coolant: true,
                ..Post::default()
            };
            match sample(&Arc::new(style), part, &post) {
                Ok((text, marks)) => {
                    shown.lines = text.lines().map(str::to_string).collect();
                    shown.marks = marks;
                }
                Err(e) => shown.why = Some(tr_said(&e)),
            }
        } else if let Ok(style) = sound.style() {
            let style = Arc::new(style);
            let plain = Post {
                dialect: control.base,
                coolant: true,
                arc_tolerance: 0.01,
                ..Post::default()
            };
            let (sample, astray) = checked(&style, &plain);
            shown.astray = astray;
            let (prog, post) = match job.then(|| self.job_in(&sound)) {
                Some(Ok(made)) => made,
                Some(Err(e)) => {
                    shown.why = Some(e);
                    (Default::default(), plain)
                }
                None => (sample, plain),
            };
            if shown.why.is_none() {
                let (text, marks) = style.marking(part, &prog, &post);
                shown.lines = text.lines().map(str::to_string).collect();
                shown.marks = marks;
            }
        }
        self.controllers.shown = Some(shown);
    }

    pub(super) fn controllers_ui(&mut self, ctx: &egui::Context) {
        if ctx
            .data_mut(|d| d.remove_temp::<bool>(asked_for()))
            .is_some()
        {
            self.open_controllers();
        }
        if !self.controllers.open {
            return;
        }
        let st = &mut self.controllers;
        if let Some(e) = st.list.get(st.at) {
            // (another control may be of another machine)
            let here = |p: Part| groups(&e.control).iter().any(|g| g.1.contains(&p));
            if !st.part.is_some_and(here) {
                st.part = Some(first(&e.control));
            }
        }
        let part = st.part.unwrap_or(Part::Begin);
        let now = (self.controllers.list.get(self.controllers.at))
            .map(|e| (e.control.clone(), part, self.controllers.job));
        if let Some(of) = now {
            if self.controllers.shown.as_ref().is_none_or(|s| s.of != of) {
                let moved = self
                    .controllers
                    .shown
                    .as_ref()
                    .is_none_or(|s| s.of.1 != of.1);
                self.controllers.look |= moved;
                self.show_program(of);
            }
        }
        let mut ask = None;
        let mut close = false;
        crate::ui::task_window(tr("Controllers"))
            .floating(1120.0, 640.0)
            .show(ctx, |ui| {
                let st = &mut self.controllers;
                top(ui, st, &mut ask);
                ui.separator();
                if st.list.is_empty() {
                    ui.add_space(24.0);
                    ui.vertical_centered(|ui| {
                        ui.label(RichText::new(tr("No controllers of your own yet")).strong());
                        ui.label(RichText::new(tr(
                            "Nurbix writes programs for eight controllers, and for lathes and wire erosion machines, as they come from their makers. Where your machine wants something else (another tool change, its own home, line numbers, a macro), begin with the one most like it and change only that.",
                        )).weak());
                        ui.add_space(8.0);
                        ui.horizontal_wrapped(|ui| {
                            for d in Dialect::every() {
                                if ui.button(tr(d.name())).clicked() {
                                    ask = Some(Ask::New(d));
                                }
                            }
                        });
                    });
                    return;
                }
                let high = (ctx.content_rect().height() - 290.0).clamp(220.0, 520.0);
                let wide = ui.available_width();
                // (a line between columns would be as high as the whole screen)
                let row = egui::Layout::left_to_right(Align::Min);
                ui.allocate_ui_with_layout(vec2(wide, high), row, |ui| {
                    ui.set_max_height(high);
                    let column = |ui: &mut egui::Ui, w: f32, add: &mut dyn FnMut(&mut egui::Ui)| {
                        ui.allocate_ui_with_layout(
                            vec2(w, high),
                            egui::Layout::top_down(Align::Min),
                            |ui| {
                                ui.set_min_size(vec2(w, high));
                                ui.set_max_width(w);
                                add(ui);
                            },
                        );
                    };
                    let rest = wide - 210.0 - 4.0 * ui.spacing().item_spacing.x - 12.0;
                    column(ui, 210.0, &mut |ui| parts(ui, st));
                    ui.separator();
                    column(ui, 0.5 * rest, &mut |ui| editor(ui, st));
                    ui.separator();
                    column(ui, 0.5 * rest, &mut |ui| program(ui, st));
                });
                ui.separator();
                ui.horizontal(|ui| {
                    let Some(e) = st.list.get(st.at) else { return };
                    let sound = st.shown.as_ref().is_some_and(|s| s.wrong.is_empty());
                    let named = !e.control.name.trim().is_empty();
                    if ui
                        .add_enabled(e.changed() && named, egui::Button::new(tr("Save")))
                        .on_hover_text(tr("Kept for you, in your library of controllers; a project keeps a copy of the one its job is written for"))
                        .clicked()
                    {
                        ask = Some(Ask::Save);
                    }
                    if ui
                        .add_enabled(sound && named, egui::Button::new(tr("Use it")))
                        .on_hover_text(tr("The machining job and the other CAM windows write their programs for it"))
                        .clicked()
                    {
                        ask = Some(Ask::Use);
                    }
                    if e.kept.is_some() && e.changed() && ui.button(tr("As it was saved")).clicked() {
                        ask = Some(Ask::Back);
                    }
                    if ui.button(tr("Close")).clicked() {
                        close = true;
                    }
                    if e.changed() {
                        ui.weak(tr("not saved yet"));
                    }
                });
            });
        if close {
            self.controllers.open = false;
        }
        if let Some(a) = ask {
            self.controller_do(a);
        }
    }

    fn controller_do(&mut self, a: Ask) {
        let at = self.controllers.at;
        match a {
            Ask::New(d) => self.new_controller(d),
            Ask::Copy => {
                let Some(e) = self.controllers.list.get(at) else {
                    return;
                };
                let mut c = e.control.clone();
                c.name = free_name(&c.name, &self.controllers.list);
                self.controllers.list.push(Edited {
                    control: c,
                    kept: None,
                });
                self.controllers.at = self.controllers.list.len() - 1;
            }
            Ask::Save => {
                let Some(e) = self.controllers.list.get_mut(at) else {
                    return;
                };
                e.control.name = e.control.name.trim().to_string();
                let path = e.kept.as_ref().map(|k| k.0.clone());
                self.status = match controls::keep(&e.control, path.as_deref()) {
                    Ok(p) => {
                        e.kept = Some((p, e.control.clone()));
                        tf!("{} saved", e.control.name)
                    }
                    Err(e) => tf!("Not saved: {}", e),
                };
            }
            Ask::Use => {
                if let Some(c) = self.controllers.list.get(at).map(|e| e.control.clone()) {
                    self.use_controller(&c);
                }
            }
            Ask::Back => {
                if let Some(e) = self.controllers.list.get_mut(at) {
                    if let Some((_, c)) = &e.kept {
                        e.control = c.clone();
                    }
                }
            }
            Ask::Remove => {
                let Some(e) = self.controllers.list.get(at) else {
                    return;
                };
                if let Some((path, _)) = &e.kept {
                    if let Err(e) = controls::remove(path) {
                        self.status = tf!("Not removed: {}", e);
                        return;
                    }
                }
                self.controllers.list.remove(at);
                let n = self.controllers.list.len();
                self.controllers.at = at.min(n.saturating_sub(1));
                self.controllers.shown = None;
            }
            Ask::Import => {
                let Some(path) = rfd::FileDialog::new()
                    .add_filter(tr("Controllers"), &[controls::ENDING, "txt"])
                    .pick_file()
                else {
                    return;
                };
                match controls::read(&path) {
                    Ok(mut c) => {
                        c.name = free_name(&c.name, &self.controllers.list);
                        self.status = tf!("{} read", c.name);
                        self.controllers.list.push(Edited {
                            control: c,
                            kept: None,
                        });
                        self.controllers.at = self.controllers.list.len() - 1;
                    }
                    Err(e) => self.status = tf!("Not read: {}", tr_said(&e)),
                }
            }
            Ask::Export => {
                let Some(e) = self.controllers.list.get(at) else {
                    return;
                };
                let Some(path) = rfd::FileDialog::new()
                    .add_filter(tr("Controllers"), &[controls::ENDING])
                    .set_file_name(format!("{}.{}", e.control.name, controls::ENDING))
                    .save_file()
                else {
                    return;
                };
                self.status = match std::fs::write(&path, e.control.write()) {
                    Ok(()) => tf!("Saved {}", path.display()),
                    Err(e) => tf!("Not saved: {}", e),
                };
            }
        }
    }
}

impl NurbixApp {
    /// `--demo controls`: a Fanuc of one's own, its tool change being written; `controls-wrong`
    /// with a word it does not know; `controls-none` with nothing in the library;
    /// `controls-wire` one of a machine with a wire, `controls-lathe` one of a lathe.
    pub(super) fn demo_controllers(&mut self, d: &str) {
        self.controllers.open = true;
        if d == "controls-none" {
            return;
        }
        if d == "controls-lathe" {
            self.new_controller(Dialect::FanucLathe);
            self.controllers.part = Some(Part::TurnTool);
            return;
        }
        if d == "controls-wire" {
            self.new_controller(Dialect::Accutex);
            self.controllers.part = Some(Part::WireLean);
            return;
        }
        self.new_controller(Dialect::Fanuc);
        self.controllers.part = Some(Part::Tool);
        if let Some(e) = self.controllers.list.last_mut() {
            e.control.name = "VMC-850".into();
            let spindle = match d {
                "controls-wrong" => "{spindel}",
                _ => "{spindle_on}",
            };
            let change = format!(
                "{{coolant_off}}\n{{spindle_off}}\n{{home}}\n{{note}}\nT{{tool:2}} M06\nT{{next:2}}\n{{stop}}\n{spindle}\n{{coolant_on}}"
            );
            e.control.set(Part::Tool, &change);
            e.control.set(Part::Decimals, "4");
        }
    }
}

enum Ask {
    New(Dialect),
    Copy,
    Save,
    Use,
    Back,
    Remove,
    Import,
    Export,
}

/// The one being changed, and what can be done with them.
fn top(ui: &mut egui::Ui, st: &mut Controllers, ask: &mut Option<Ask>) {
    ui.horizontal_wrapped(|ui| {
        if !st.list.is_empty() {
            let name = |e: &Edited| match e.changed() {
                true => format!("{} *", e.control.name),
                false => e.control.name.clone(),
            };
            let now = st.list.get(st.at).map(name).unwrap_or_default();
            crate::ui::list(ui, "controllers", 220.0)
                .selected_text(now)
                .show_ui(ui, |ui| {
                    for k in 0..st.list.len() {
                        if ui.selectable_label(k == st.at, name(&st.list[k])).clicked() {
                            (st.at, st.sure) = (k, false);
                        }
                    }
                });
        }
        ui.menu_button(tr("New"), |ui| {
            ui.weak(tr("like"));
            for d in Dialect::every() {
                if d == Dialect::WIRE[0] {
                    ui.separator();
                    ui.weak(tr("Wire erosion machines"));
                }
                if ui.button(tr(d.name())).clicked() {
                    *ask = Some(Ask::New(d));
                    ui.close();
                }
            }
        });
        let some = !st.list.is_empty();
        if ui
            .add_enabled(some, egui::Button::new(tr("Copy")))
            .clicked()
        {
            *ask = Some(Ask::Copy);
        }
        if ui.button(tr("Import…")).clicked() {
            *ask = Some(Ask::Import);
        }
        if ui
            .add_enabled(some, egui::Button::new(tr("Export…")))
            .clicked()
        {
            *ask = Some(Ask::Export);
        }
        if st.sure {
            ui.label(tr("Throw it away for good?"));
            if ui.button(tr("Yes")).clicked() {
                *ask = Some(Ask::Remove);
                st.sure = false;
            }
            if ui.button(tr("No")).clicked() {
                st.sure = false;
            }
        } else if ui
            .add_enabled(some, egui::Button::new(tr("Remove")))
            .clicked()
        {
            st.sure = true;
        }
    });
    if let Some(e) = st.list.get_mut(st.at) {
        ui.horizontal(|ui| {
            crate::ui::named(ui, tr("Name"));
            ui.add(egui::TextEdit::singleline(&mut e.control.name).desired_width(220.0));
            ui.weak(tf!("like {}", tr(e.control.base.name())));
        });
    }
}

/// The parts of the control, the ones changed and the ones in trouble told apart.
fn parts(ui: &mut egui::Ui, st: &mut Controllers) {
    let Some(e) = st.list.get(st.at) else { return };
    let colours = crate::ui::palette(ui.ctx());
    let wrong: Vec<Part> = match &st.shown {
        Some(s) => s.wrong.iter().map(|w| w.part).collect(),
        None => Vec::new(),
    };
    let now = st.part.unwrap_or(Part::Begin);
    egui::ScrollArea::vertical()
        .id_salt("control-parts")
        .auto_shrink(false)
        .show(ui, |ui| {
            for (title, list) in groups(&e.control) {
                ui.add_space(4.0);
                ui.label(RichText::new(tr(title)).small().color(colours.text_faint));
                for p in list {
                    let a = p.about();
                    let colour = match (wrong.contains(p), e.control.changed(*p)) {
                        (true, _) => colours.danger,
                        (_, true) => colours.accent,
                        _ => colours.text,
                    };
                    let text = RichText::new(tr(a.name)).color(colour);
                    let empty = e.control.text(*p).trim().is_empty();
                    let layout = egui::Layout::top_down_justified(Align::Min);
                    let r = ui
                        .with_layout(layout, |ui| {
                            ui.add(egui::Button::selectable(
                                *p == now,
                                match empty {
                                    true => text.italics().color(match colour == colours.text {
                                        true => colours.text_faint,
                                        false => colour,
                                    }),
                                    false => text,
                                },
                            ))
                        })
                        .inner;
                    if r.on_hover_text(tr(a.help)).clicked() {
                        st.part = Some(*p);
                    }
                }
            }
        });
}

/// The text of a part, and the words it may use.
fn editor(ui: &mut egui::Ui, st: &mut Controllers) {
    let part = st.part.unwrap_or(Part::Begin);
    let Some(e) = st.list.get_mut(st.at) else {
        return;
    };
    let colours = crate::ui::palette(ui.ctx());
    let c = &mut e.control;
    let a = part.about();
    ui.label(RichText::new(tr(a.name)).strong());
    ui.label(RichText::new(tr(a.help)).weak());
    ui.add_space(4.0);
    let was = c.text(part).to_string();
    let mut text = was.clone();
    let id = egui::Id::unique(("control-text", part.about().key, st.at));
    let mono = egui::TextStyle::Monospace;
    match a.kind {
        Kind::Choice(of) => {
            for o in of {
                ui.radio_value(&mut text, o.to_string(), *o);
            }
        }
        Kind::Whole => {
            let mut v = was.trim().parse::<u32>().unwrap_or(0);
            if ui
                .add(egui::DragValue::new(&mut v).range(0..=99_999))
                .changed()
            {
                text = v.to_string();
            }
        }
        Kind::Line => {
            ui.add(
                egui::TextEdit::singleline(&mut text)
                    .id(id)
                    .font(mono)
                    .desired_width(f32::INFINITY),
            );
        }
        Kind::Lines(_) | Kind::Move(_) => {
            // (what is typed stands as it is until the next part, blank lines at the end too)
            let typed = ui.data(|d| d.get_temp::<(String, String)>(id));
            if let Some((kept, full)) = typed.filter(|t| t.0 == was) {
                debug_assert!(kept == was);
                text = full;
            }
            egui::ScrollArea::both()
                .id_salt("control-editor")
                .max_height(230.0)
                .show(ui, |ui| {
                    ui.add(
                        egui::TextEdit::multiline(&mut text)
                            .id(id)
                            .font(mono)
                            .desired_rows(8)
                            .desired_width(f32::INFINITY),
                    );
                });
        }
    }
    if let Kind::Lines(words) | Kind::Move(words) = a.kind {
        if !words.is_empty() {
            ui.add_space(2.0);
            ui.label(
                RichText::new(tr("Words (a click writes one where the cursor is):"))
                    .small()
                    .weak(),
            );
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = vec2(4.0, 4.0);
                for w in words {
                    let word = format!("{{{}}}", w.key());
                    let b = egui::Button::new(RichText::new(&word).monospace().small());
                    if ui.add(b).on_hover_text(tr(w.help())).clicked() {
                        put_in(ui.ctx(), id, &mut text, &word);
                    }
                }
            });
        }
        let how = match a.kind {
            Kind::Move(_) => tr("{x:0} writes a whole number, {x:3} one of three digits at least. A word in <> is written only where it is not in force already."),
            _ => tr("{tool:2} writes a number with two digits at least, {tool:0} a whole one. A line whose words all stand for nothing is left out."),
        };
        ui.label(RichText::new(how).small().weak());
    }
    if text != was {
        c.set(part, &text);
        let now = c.text(part).to_string();
        ui.data_mut(|d| d.insert_temp(id, (now, text)));
    }
    if let Some(s) = &st.shown {
        for w in s.wrong.iter().filter(|w| w.part == part) {
            ui.label(RichText::new(tr_said(&w.what)).color(colours.danger));
        }
        // (a part that is wrong elsewhere would otherwise hold everything up unseen)
        let others: Vec<&Trouble> = s.wrong.iter().filter(|w| w.part != part).collect();
        if let Some(w) = others.first() {
            let name = tr(w.part.about().name);
            let said = tf!("{}: {}", name, tr_said(&w.what));
            if ui.link(RichText::new(said).color(colours.danger)).clicked() {
                st.part = Some(w.part);
            }
        }
    }
    if c.changed(part) {
        ui.add_space(6.0);
        ui.separator();
        ui.horizontal(|ui| {
            ui.weak(tf!("{} has:", tr(c.base.name())));
            if ui.small_button(tr("Take it")).clicked() {
                c.reset(part);
                ui.data_mut(|d| d.remove::<(String, String)>(id));
            }
        });
        let other = standard(c.base, part);
        let other = match other.is_empty() {
            true => tr("(nothing)"),
            false => other,
        };
        egui::ScrollArea::both()
            .id_salt("control-other")
            .show(ui, |ui| {
                ui.label(RichText::new(other).monospace().color(colours.text_dim));
            });
    }
}

/// `word` written where the cursor of the text `id` is, or at its end.
fn put_in(ctx: &egui::Context, id: egui::Id, text: &mut String, word: &str) {
    let n = text.chars().count();
    let mut state = egui::text_edit::TextEditState::load(ctx, id).unwrap_or_default();
    let (a, b) = match state.cursor.char_range() {
        Some(r) => {
            let (a, b) = (usize::from(r.primary.index), usize::from(r.secondary.index));
            (a.min(b).min(n), a.max(b).min(n))
        }
        None => (n, n),
    };
    let byte = |k: usize| text.char_indices().nth(k).map_or(text.len(), |c| c.0);
    let (from, to) = (byte(a), byte(b));
    text.replace_range(from..to, word);
    let at = egui::text::CCursor::new(a + word.chars().count());
    state
        .cursor
        .set_char_range(Some(egui::text::CCursorRange::one(at)));
    state.store(ctx, id);
    ctx.memory_mut(|m| m.request_focus(id));
}

/// The program as the control writes it.
fn program(ui: &mut egui::Ui, st: &mut Controllers) {
    let colours = crate::ui::palette(ui.ctx());
    let mill = |e: &Edited| e.control.base.machine() == Machine::Mill;
    ui.horizontal(|ui| {
        ui.selectable_value(&mut st.job, false, tr("A sample"))
            .on_hover_text(tr("A short program with a bit of everything"));
        if st.list.get(st.at).is_some_and(mill) {
            ui.selectable_value(&mut st.job, true, tr("The machining job"));
        } else {
            st.job = false;
        }
    });
    let Some(s) = &st.shown else { return };
    if let Some(why) = &s.why {
        ui.weak(tr_said(why));
    } else if !s.wrong.is_empty() {
        let like = tr(s.of.0.base.name());
        let said = tf!("With what {} has where something is wrong", like);
        ui.label(RichText::new(said).small().color(colours.warn));
    } else {
        let (said, colour) = match s.astray {
            Some(d) if d < 0.05 => (
                tr("Read back, the tool goes the same way").to_string(),
                colours.text_dim,
            ),
            Some(d) => (
                tf!("Read back, the tool goes {} mm astray: a number is missing or stands for something else", format!("{d:.2}")),
                colours.warn,
            ),
            None => (
                tr("Nurbix cannot read this program back to check it").to_string(),
                colours.warn,
            ),
        };
        ui.label(RichText::new(said).small().color(colour))
            .on_hover_text(tr("The sample, written for this controller, is read again and its path compared with the one meant. What the machine makes of it, only the machine can tell: try new programs in the air first."));
    }
    let font = egui::TextStyle::Monospace.resolve(ui.style());
    let high = ui.fonts_mut(|f| f.row_height(&font)) + 1.0;
    let first = s.marks.iter().position(|m| *m);
    let mut area = egui::ScrollArea::both()
        .id_salt("control-program")
        .auto_shrink(false);
    if std::mem::take(&mut st.look) {
        if let Some(k) = first {
            let step = high + ui.spacing().item_spacing.y;
            area = area.vertical_scroll_offset((k as f32 * step - 80.0).max(0.0));
        }
    }
    area.show_rows(ui, high, s.lines.len(), |ui, rows| {
        for k in rows {
            let marked = s.marks.get(k) == Some(&true);
            let wide = ui.available_width();
            let text = RichText::new(&s.lines[k]).monospace();
            let galley = egui::WidgetText::from(text).into_galley(
                ui,
                Some(egui::TextWrapMode::Extend),
                f32::INFINITY,
                egui::TextStyle::Monospace,
            );
            let (r, _) =
                ui.allocate_exact_size(vec2(wide.max(galley.size().x + 8.0), high), Sense::hover());
            if marked {
                ui.painter().rect_filled(r, 2.0, colours.accent_soft);
            }
            let colour: Color32 = match marked {
                true => colours.text,
                false => colours.text_dim,
            };
            ui.painter().galley(r.min + vec2(4.0, 0.0), galley, colour);
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use nurbix_mesh::control::PARTS;

    #[test]
    fn every_part_of_a_control_is_listed_once() {
        for d in [Dialect::Fanuc, Dialect::Robocut, Dialect::FanucLathe] {
            let groups = groups(&Control::new("any", d));
            let listed: Vec<Part> = groups.iter().flat_map(|g| g.1.iter().copied()).collect();
            for a in PARTS {
                let here = a.part.serves(d.machine());
                assert_eq!(
                    listed.iter().filter(|p| **p == a.part).count(),
                    usize::from(here),
                    "{}",
                    a.key
                );
            }
        }
    }

    #[test]
    fn everything_told_of_a_control_has_its_turkish() {
        let known = crate::i18n::known();
        let groups = GROUPS.iter().chain(&WIRE).chain(&TURN).chain(&WRITING);
        let mut missing: Vec<&str> = groups.map(|g| g.0).collect();
        missing.extend(PARTS.iter().flat_map(|a| [a.name, a.help]));
        missing.extend(nurbix_mesh::control::W::ALL.iter().map(|w| w.help()));
        missing.retain(|t| !known.contains(t));
        assert!(
            missing.is_empty(),
            "no Turkish for:\n{}",
            missing.join("\n")
        );
        for said in [
            "there is no word '{spindel}'",
            "'{peck}' means nothing here",
            "'{x:a}': after the colon a number of digits",
            "'{x} / {X}' has to be in it",
            "a whole number is needed",
            "six are needed, with spaces between them",
            "letters and digits are needed",
            "'GRBL 1.1' has no rotary axes",
            "no controller 'x': neither one of Nurbix's, nor one of yours, nor the file of one",
        ] {
            assert!(crate::i18n::has_turkish(said), "{said}");
        }
        // (and what is told with something behind it)
        for head in [
            "one of",
            "'<' without '>'",
            "the control 'Mine' cannot be used",
        ] {
            assert!(crate::i18n::has_turkish(&format!("{head}: 1")), "{head}");
        }
    }

    #[test]
    fn a_word_goes_in_where_the_cursor_is() {
        let ctx = egui::Context::default();
        let id = egui::Id::unique("t");
        let mut text = "M6 Tü".to_string();
        put_in(&ctx, id, &mut text, "{tool}");
        assert_eq!(text, "M6 Tü{tool}");
        let mut state = egui::text_edit::TextEditState::default();
        let two = |a, b| {
            let at = egui::text::CCursor::new;
            egui::text::CCursorRange::two(at(a), at(b))
        };
        state.cursor.set_char_range(Some(two(5, 3)));
        state.store(&ctx, id);
        put_in(&ctx, id, &mut text, "{next}");
        assert_eq!(text, "M6 {next}{tool}");
    }
}
