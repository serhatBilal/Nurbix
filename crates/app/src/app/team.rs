//! Several people on one project: who has it open, a file somebody else saved meanwhile, its
//! approval, and comments with what is drawn over the view (see [`crate::hold`],
//! [`crate::approval`] and [`crate::remarks`]). File ▸ Working together, and a strip over the
//! view that tells when somebody else is at the project.

use super::NurbixApp;
use crate::approval::{self, State, Step};
use crate::hold::{self, Base, Hold, Holder, Newer, Now, Watch};
use crate::i18n::{tf, tr};
use crate::model::pick_hit;
use crate::remarks::{Form, Mark, Pin, Talk, View, What, COLORS, FORMS};
use crate::ui::{self, icons, icons::Icon};
use eframe::egui::{self, pos2, Color32, Pos2, Rect, Shape, Stroke, Vec2};
use nurbix_nurbs::Vec3;
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// A comment being written.
#[derive(Clone, Debug, Default)]
struct Draft {
    text: String,
    at: Option<Pin>,
    /// The next click gives its place.
    pointing: bool,
    /// The view it was begun in, once something is drawn over it.
    view: Option<View>,
    marks: Vec<Mark>,
    form: Option<Form>,
    color: u8,
    /// What the next text placed says.
    words: String,
    /// The mark under the pointer.
    drawing: Option<Mark>,
}

/// Why the project cannot simply be saved.
#[derive(Clone, Debug)]
enum Why {
    Theirs(Holder),
    Newer(Newer),
    Protected,
    Approved(Step),
}

/// A question asked before the project is written to `path`.
#[derive(Clone, Debug)]
struct Question {
    path: PathBuf,
    why: Why,
}

#[derive(Default)]
pub struct TeamState {
    pub open: bool,
    watch: Option<Watch>,
    question: Option<Question>,
    /// What was agreed to for the next writing: taking it over, writing over a newer one,
    /// changing what is approved.
    agreed: [bool; 3],
    draft: Option<Draft>,
    picked: Option<String>,
    reply: String,
    /// Comments that are done are listed, too.
    all: bool,
    /// The note of the next step of its approval.
    note: String,
    name: Option<String>,
    /// The comments as last seen: new ones are told of.
    seen: Option<Arc<Vec<Talk>>>,
}

/// What is asked for in the window.
enum Ask {
    New,
    Add,
    Drop,
    Pick(String),
    Say(What, String),
    Step(State),
    Take,
    Load,
}

fn same_file(a: &Path, b: &Path) -> bool {
    let whole = |p: &Path| std::fs::canonicalize(p).unwrap_or_else(|_| p.to_path_buf());
    a == b || whole(a) == whole(b)
}

/// "today 14:05" would need the time zone, which the standard library does not know: the time
/// that has gone by since is as good and needs none.
fn ago(when: u64) -> String {
    let s = hold::now().saturating_sub(when);
    match s {
        0..=89 => tr("just now").to_string(),
        90..=5399 => tf!("{} min ago", (s + 30) / 60),
        5400..=129_599 => tf!("{} h ago", (s + 1800) / 3600),
        _ => tf!("{} days ago", (s + 43_200) / 86_400),
    }
}

fn color_of(k: u8) -> Color32 {
    let c = COLORS[k as usize % COLORS.len()];
    Color32::from_rgb(c[0], c[1], c[2])
}

/// From the view's measure (from its middle, in parts of its height) to the screen and back.
fn on_screen(rect: Rect, p: [f32; 2]) -> Pos2 {
    rect.center() + Vec2::new(p[0], -p[1]) * rect.height()
}

fn in_view(rect: Rect, p: Pos2) -> [f32; 2] {
    let d = (p - rect.center()) / rect.height().max(1.0);
    let round = |v: f32| (v * 1e4).round() / 1e4;
    [round(d.x), round(-d.y)]
}

fn draw_mark(painter: &egui::Painter, rect: Rect, m: &Mark) {
    let ink = color_of(m.color);
    let st = Stroke::new(2.5_f32, ink);
    let pts: Vec<Pos2> = m.at.iter().map(|p| on_screen(rect, *p)).collect();
    let (Some(a), Some(b)) = (pts.first().copied(), pts.last().copied()) else {
        return;
    };
    match m.form {
        Form::Pen => {
            painter.add(Shape::line(pts, st));
        }
        Form::Line => {
            painter.line_segment([a, b], st);
        }
        Form::Arrow => {
            painter.line_segment([a, b], st);
            let d = (b - a).normalized();
            let long = 14.0f32.min(0.5 * (b - a).length());
            for s in [-1.0, 1.0] {
                let side = Vec2::new(-d.y, d.x) * (0.45 * s);
                painter.line_segment([b, b - (d - side) * long], st);
            }
        }
        Form::Box => {
            painter.rect_stroke(Rect::from_two_pos(a, b), 2.0, st, egui::StrokeKind::Middle);
        }
        Form::Ellipse => {
            let r = Rect::from_two_pos(a, b);
            painter.add(Shape::ellipse_stroke(r.center(), r.size() * 0.5, st));
        }
        Form::Text => {
            let pal = ui::palette(painter.ctx());
            let font = egui::FontId::proportional(15.0);
            let galley = painter.layout(m.text.clone(), font, ink, 320.0);
            let back = Rect::from_min_size(a, galley.size()).expand2(Vec2::new(5.0, 3.0));
            painter.rect_filled(back, 4.0, pal.panel.gamma_multiply(0.85));
            painter.galley(a, galley, ink);
        }
    }
}

fn form_icon(f: Form) -> (Icon, &'static str) {
    match f {
        Form::Pen => (Icon::Pen, "Draw freely"),
        Form::Line => (Icon::SkLine, "A line"),
        Form::Arrow => (Icon::ArrowMark, "An arrow"),
        Form::Box => (Icon::SkRect, "A box"),
        Form::Ellipse => (Icon::SkEllipse, "An ellipse"),
        Form::Text => (Icon::SkText, "A text"),
    }
}

impl NurbixApp {
    /// From now on the project at `path` is looked after: others are told that it is open here,
    /// and its file is watched.
    pub(super) fn watch_file(&mut self, path: &Path, base: Base) {
        // (the one before is let go of first: it may be the same file)
        self.team.watch = None;
        self.team.seen = None;
        let me = Holder::here(self.autosave.as_ref().map(|s| s.lock_name()));
        let tell = self.autosave.is_some() && hold::told();
        let window = self.window.clone();
        let w = Watch::new(path, me, base, (tell, Default::default()), move || {
            window.request_repaint();
        });
        self.team.watch = Some(w);
    }

    /// The project is no longer that of a file, or is closed.
    pub(super) fn unwatch(&mut self) {
        self.team.watch = None;
        self.team.seen = None;
    }

    fn team_now(&self) -> Option<Now> {
        self.team.watch.as_ref().map(Watch::now)
    }

    /// Whether the project may be written to `path` just so; if not, it is asked what to do.
    pub(super) fn may_save(&mut self, path: &Path) -> bool {
        let agreed = std::mem::take(&mut self.team.agreed);
        let watch = self.team.watch.as_ref();
        let own = watch.filter(|w| same_file(&w.project, path));
        let why = match own {
            Some(w) => {
                let mut now = w.look();
                if agreed[0] && matches!(now.hold, Hold::Theirs { .. }) {
                    now = w.take_over();
                }
                match (now.hold, now.newer) {
                    (Hold::Theirs { by, .. }, _) => Some(Why::Theirs(by)),
                    (Hold::Protected, _) => Some(Why::Protected),
                    (_, Some(n)) if !agreed[1] => Some(Why::Newer(n)),
                    _ => None,
                }
            }
            None => hold::others(path).filter(|_| !agreed[0]).map(Why::Theirs),
        };
        let why = why.or_else(|| {
            let last = self.settings.approval.last()?;
            let held = last.state == State::Approved && self.dirty && own.is_some();
            (held && !agreed[2]).then(|| Why::Approved(last.clone()))
        });
        if let Some(why) = why {
            let path = path.to_path_buf();
            self.team.agreed = agreed;
            self.team.question = Some(Question { path, why });
            return false;
        }
        true
    }

    /// Writing over a file somebody else saved meanwhile: theirs stays as a revision.
    pub(super) fn keep_theirs(&mut self, path: &Path) {
        let own = |w: &&Watch| same_file(&w.project, path);
        let now = self.team.watch.as_ref().filter(own).map(Watch::now);
        let Some(n) = now.and_then(|n| n.newer) else {
            return;
        };
        let who = n.who.unwrap_or_else(|| "?".into());
        if let Ok(text) = std::fs::read_to_string(path) {
            let note = tf!("As {} saved it, before it was written over", who);
            let _ = crate::revisions::add(path, &text, &note, n.time);
        }
    }

    /// `text` was written to `path`.
    pub(super) fn wrote_file(&mut self, path: &Path, text: &str) {
        match &self.team.watch {
            Some(w) if same_file(&w.project, path) => w.wrote(text),
            _ => self.watch_file(path, Base::Text(text)),
        }
    }

    /// The question before saving.
    pub(super) fn save_question_ui(&mut self, ctx: &egui::Context) {
        let Some(q) = self.team.question.clone() else {
            return;
        };
        let name = q.path.file_name().unwrap_or_default().to_string_lossy();
        let (head, text, go) = match &q.why {
            Why::Theirs(h) => (
                tr("Somebody else has this project open"),
                if h.is_here() {
                    tf!("“{}” is open in another window of Nurbix on this computer. If both save it, one loses what the other did.", name)
                } else {
                    tf!("{} opened “{}” on {} ({}) and has not closed it. If both save it, one loses what the other did.", h.who, name, h.machine, ago(h.since))
                },
                Some(tr("Take it over and save")),
            ),
            Why::Newer(n) => (
                tr("The file is newer than what you opened"),
                match &n.who {
                    Some(who) => tf!("“{}” was saved by {} ({}), after you opened it. Written over, that version stays as a revision.", name, who, ago(n.time)),
                    None => tf!("“{}” was changed ({}) after you opened it. Written over, that version stays as a revision.", name, ago(n.time)),
                },
                Some(tr("Write over it")),
            ),
            Why::Protected => (
                tr("The file is write-protected"),
                tf!("“{}” or its folder cannot be written to.", name),
                None,
            ),
            Why::Approved(s) => (
                tr("This project is approved"),
                match s.revision {
                    Some(r) => tf!("{} approved it ({}). Saved with your changes it is in work again; what was approved stays as revision {}.", s.who, ago(s.when), r),
                    None => tf!("{} approved it ({}). Saved with your changes it is in work again.", s.who, ago(s.when)),
                },
                Some(tr("Save, in work again")),
            ),
        };
        let (mut yes, mut copy, mut load, mut stay) = (false, false, false, false);
        let id = egui::Id::unique("before saving");
        let area = egui::Modal::default_area(id).fade_in(false);
        let frame = egui::Frame::popup(&ctx.global_style()).inner_margin(18.0);
        let shut = egui::Modal::new(id)
            .area(area)
            .frame(frame)
            .show(ctx, |ui| {
                ui.set_width(440.0f32.min(ctx.content_rect().width() - 40.0));
                ui.heading(head);
                ui.add_space(4.0);
                ui.label(text);
                ui.add_space(12.0);
                ui.horizontal_wrapped(|ui| {
                    let first = |t: &str| {
                        let t = egui::RichText::new(t).color(Color32::WHITE);
                        egui::Button::new(t).fill(ui::palette(ctx).accent)
                    };
                    match (&q.why, go) {
                        // (what loses nothing is offered first)
                        (Why::Approved(_), Some(go)) => {
                            yes = ui.add(first(go)).clicked();
                            copy = ui.button(tr("Save a copy…")).clicked();
                        }
                        (why, go) => {
                            copy = ui.add(first(tr("Save a copy…"))).clicked();
                            if matches!(why, Why::Newer(_)) {
                                load = (ui.button(tr("Open the newer one")))
                                    .on_hover_text(tr("Without what you changed here"))
                                    .clicked();
                            }
                            yes = go.is_some_and(|g| ui.button(g).clicked());
                        }
                    }
                    stay = ui.button(tr("Cancel")).clicked();
                });
            });
        stay |= shut.should_close();
        if !(yes || copy || load || stay) {
            return;
        }
        self.team.question = None;
        if yes {
            let k = match q.why {
                Why::Theirs(_) => 0,
                Why::Newer(_) => 1,
                _ => 2,
            };
            self.team.agreed[k] = true;
            self.save_to(q.path);
            return;
        }
        self.team.agreed = [false; 3];
        if copy {
            self.save_as();
        } else if load {
            self.load_again();
        }
    }

    /// The project's file as it is now, in place of the model; the view stays.
    fn load_again(&mut self) {
        let Some(path) = self.path.clone() else {
            return;
        };
        let view = self.camera.clone();
        let comments = (self.team.open, self.team.picked.clone());
        self.open_project_path(&path);
        (self.team.open, self.team.picked) = comments;
        self.camera = view;
        self.fit_pending = false;
        self.was_empty = false;
    }

    /// The strip over the view: somebody else is at the project, or was.
    pub(super) fn team_strip(&mut self, ui: &mut egui::Ui) {
        let Some(now) = self.team_now() else {
            return;
        };
        let (text, take, load) = match (&now.hold, &now.newer) {
            (Hold::Theirs { by, lost: true }, _) => (
                tf!("{} has taken this project over ({}). What you change here can be saved as a copy.", by.who, by.machine),
                Some(tr("Take it back")),
                now.newer.is_some(),
            ),
            (Hold::Theirs { by, .. }, None) => (
                if by.is_here() {
                    tr("This project is open in another window of Nurbix on this computer. What you change here can be saved as a copy.").to_string()
                } else {
                    tf!("{} opened this project on {} ({}) and has not closed it. What you change here can be saved as a copy.", by.who, by.machine, ago(by.since))
                },
                Some(tr("Take it over")),
                false,
            ),
            (_, Some(n)) => (
                match &n.who {
                    Some(who) => tf!("{} has saved a newer version ({}).", who, ago(n.time)),
                    None => tf!("The project's file was changed outside this window ({}).", ago(n.time)),
                },
                None,
                true,
            ),
            (Hold::Free(by), None) => (
                tf!("{} has closed the project: it can be saved here now.", by.who),
                Some(tr("Edit it here")),
                false,
            ),
            _ => return,
        };
        let pal = ui::palette(ui.ctx());
        let frame = egui::Frame::new()
            .fill(pal.base.lerp_to_gamma(pal.warn, 0.18))
            .inner_margin(egui::Margin::symmetric(10, 5));
        let mut ask = None;
        egui::Panel::top("team").frame(frame).show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(text);
                if load {
                    let b = ui.button(tr("Open the newer one"));
                    let b = match self.dirty {
                        true => b.on_hover_text(tr("Without what you changed here")),
                        false => b,
                    };
                    if b.clicked() {
                        ask = Some(Ask::Load);
                    }
                }
                if let Some(t) = take {
                    if ui.button(t).clicked() {
                        ask = Some(Ask::Take);
                    }
                }
                if self.dirty && ui.button(tr("Save a copy…")).clicked() {
                    self.save_as();
                }
            });
        });
        match ask {
            Some(Ask::Load) => self.load_again(),
            Some(Ask::Take) => self.take_project_over(),
            _ => {}
        }
    }

    fn take_project_over(&mut self) {
        if let Some(w) = &self.team.watch {
            let now = w.take_over();
            self.status = match now.hold {
                Hold::Mine => tr("The project is yours to save now").into(),
                _ => tr("The project could not be taken over").into(),
            };
        }
    }

    /// Whether others commented since it was last looked: that is told.
    pub(super) fn team_tick(&mut self) {
        let Some(now) = self.team_now() else {
            return;
        };
        let Some(seen) = self.team.seen.replace(now.talks.clone()) else {
            return;
        };
        if Arc::ptr_eq(&seen, &now.talks) {
            return;
        }
        let me = hold::name();
        let said = |all: &[Talk]| -> Vec<(u64, String)> {
            let one = |t: &Talk| {
                let first = (t.when, t.who.clone());
                let more = t.replies.iter().map(|r| (r.when, r.who.clone()));
                std::iter::once(first).chain(more).collect::<Vec<_>>()
            };
            all.iter().flat_map(one).collect()
        };
        let before = said(&seen);
        let new = (said(&now.talks).into_iter())
            .filter(|s| s.1 != me && !before.contains(s))
            .max();
        if let Some((_, who)) = new {
            self.status = tf!("{} commented", who);
        }
    }

    /// At the right of the status bar: where the project stands, and its open comments.
    pub(super) fn team_status(&mut self, ui: &mut egui::Ui) {
        let Some(now) = self.team_now() else {
            return;
        };
        let open = now.talks.iter().filter(|t| t.done.is_none()).count();
        if open > 0 {
            let b = egui::Button::new(tf!("Comments: {}", open)).small();
            if ui.add(b).clicked() {
                self.team.open = true;
            }
        }
        let state = approval::state(&self.settings.approval);
        if state != State::InWork {
            let b = ui::badge(ui, tr(state.name())).interact(egui::Sense::click());
            if let Some(s) = self.settings.approval.last() {
                if b.on_hover_text(format!("{} · {}", s.who, ago(s.when)))
                    .clicked()
                {
                    self.team.open = true;
                }
            }
        }
    }

    /// Takes a step of the project's approval, and keeps it in the file.
    pub(super) fn approval_step(&mut self, state: State, note: &str) -> Result<(), String> {
        let path = self.path.clone().ok_or("save the project first")?;
        let when = hold::now();
        let mut step = Step {
            state,
            who: hold::name(),
            when,
            note: note.trim().to_string(),
            revision: None,
            changed: false,
        };
        let was = (
            self.settings.approval.clone(),
            self.settings.drawing.clone(),
        );
        if state == State::Approved {
            let next = crate::revisions::list(&path).iter().map(|r| r.number).max();
            step.revision = Some(next.unwrap_or(0) + 1);
        }
        let mut words = tf!("Approved by {}", step.who);
        if !step.note.is_empty() {
            words = format!("{words}: {}", step.note);
        }
        // (the changes that lie here are what is sent, approved or called obsolete)
        approval::step(&mut self.settings, step)?;
        self.team.agreed[2] = true;
        self.stepping = true;
        let saved = self.save_to(path.clone());
        self.stepping = false;
        if !saved {
            (self.settings.approval, self.settings.drawing) = was;
            return Ok(());
        }
        if state == State::Approved {
            let text = crate::partfile::text_at(&self.bodies, &self.settings, &path);
            crate::revisions::add(&path, &text, &words, when)?;
        }
        self.status = tf!("The project is now: {}", tr(state.name()));
        Ok(())
    }

    /// Begins a comment, on the place `at` of a body if there is one.
    pub(super) fn begin_comment(&mut self) {
        self.team.open = true;
        if self.path.is_none() {
            self.status = tr("Save the project first").into();
            return;
        }
        self.team.picked = None;
        self.team.draft = Some(Draft {
            pointing: true,
            ..Draft::default()
        });
    }

    fn view_of_talk(&mut self, t: &Talk) {
        if let Some(v) = &t.view {
            self.view_turn = None;
            v.put(&mut self.camera);
        }
        self.team.picked = Some(t.id.clone());
        self.team.reply.clear();
    }

    /// Whether the pointer belongs to a comment being written, and not to the model.
    pub(super) fn team_busy(&self) -> bool {
        let on = |d: &Draft| d.pointing || d.form.is_some();
        self.team.open && self.team.draft.as_ref().is_some_and(on)
    }

    /// A comment's place clicked, or something drawn over the view.
    pub(super) fn team_input(&mut self, ui: &egui::Ui, rect: Rect, resp: &egui::Response) {
        if !self.team.open {
            return;
        }
        let Some(mut d) = self.team.draft.take() else {
            return;
        };
        let pressed = egui::PointerButton::Primary;
        if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
            d.pointing = false;
            d.form = None;
            d.drawing = None;
        }
        if d.pointing {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
            let at = resp
                .interact_pointer_pos()
                .filter(|_| resp.clicked_by(pressed));
            if let Some(p) = at {
                let (o, dir) = self.view_ray(rect, p);
                let hit = pick_hit(&self.shown_bodies(), &self.cache, o, dir);
                if let Some((id, world)) = hit {
                    let back = (self.bodies.iter().find(|b| b.id == id))
                        .map(|b| b.world_xform().inverse().point(world));
                    d.at = back.map(|p| Pin {
                        body: id,
                        point: [p.x, p.y, p.z],
                    });
                    d.pointing = false;
                }
            }
        } else if let Some(form) = d.form {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
            // (what is drawn belongs to the view it is drawn over)
            let fits = d.view.as_ref().is_none_or(|v| v.is(&self.camera));
            let pos = ui.input(|i| i.pointer.latest_pos());
            if form == Form::Text {
                let at = resp
                    .interact_pointer_pos()
                    .filter(|_| resp.clicked_by(pressed));
                if let Some(p) = at.filter(|_| fits && !d.words.trim().is_empty()) {
                    d.marks.push(Mark {
                        form,
                        color: d.color,
                        at: vec![in_view(rect, p)],
                        text: std::mem::take(&mut d.words).trim().to_string(),
                    });
                }
            } else if let Some(p) = pos.filter(|_| fits) {
                let start = ui.input(|i| i.pointer.press_origin());
                if resp.drag_started_by(pressed) {
                    let from = in_view(rect, start.unwrap_or(p));
                    d.drawing = Some(Mark {
                        form,
                        color: d.color,
                        at: vec![from, in_view(rect, p)],
                        text: String::new(),
                    });
                } else if let Some(m) = d.drawing.as_mut().filter(|_| resp.dragged_by(pressed)) {
                    let (q, last) = (in_view(rect, p), m.at.last().copied().unwrap_or_default());
                    if form != Form::Pen {
                        m.at.truncate(1);
                        m.at.push(q);
                    } else if (q[0] - last[0]).hypot(q[1] - last[1]) > 0.003 && m.at.len() < 2000 {
                        m.at.push(q);
                    }
                }
            }
            if resp.drag_stopped_by(pressed) {
                d.marks.extend(d.drawing.take());
            }
            if !d.marks.is_empty() && d.view.is_none() {
                d.view = Some(View::of(&self.camera));
            }
        }
        self.team.draft = Some(d);
    }

    /// Where a comment's place is on the screen.
    fn pin_on_screen(&self, rect: Rect, pin: &Pin) -> Option<Pos2> {
        let b = self.bodies.iter().find(|b| b.id == pin.body && b.visible)?;
        let p = b
            .world_xform()
            .point(Vec3::new(pin.point[0], pin.point[1], pin.point[2]));
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let q = self.camera.project(p, w, h)?;
        let at = pos2(rect.left() + q[0] as f32, rect.top() + q[1] as f32);
        rect.contains(at).then_some(at)
    }

    /// The comments listed: those that are open, and the one picked.
    fn talks_shown<'a>(&self, talks: &'a [Talk]) -> Vec<&'a Talk> {
        let picked = self.team.picked.as_ref();
        (talks.iter())
            .filter(|t| self.team.all || t.done.is_none() || Some(&t.id) == picked)
            .collect()
    }

    /// The comments' places over the model, and what is drawn over the view of the one picked.
    pub(super) fn team_paint(&mut self, ui: &egui::Ui, rect: Rect) {
        if !self.team.open {
            return;
        }
        let Some(now) = self.team_now() else {
            return;
        };
        let pal = ui::palette(ui.ctx());
        let painter = ui.painter_at(rect);
        let mut clicked = None;
        for t in self.talks_shown(&now.talks) {
            let Some(at) = t.at.as_ref().and_then(|p| self.pin_on_screen(rect, p)) else {
                continue;
            };
            let on = self.team.picked.as_ref() == Some(&t.id);
            let fill = match (&t.done, on) {
                (Some(_), _) => pal.text_faint,
                (_, true) => pal.accent,
                _ => color_of(1),
            };
            let (head, r) = (at + Vec2::new(13.0, -19.0), if on { 12.0 } else { 10.5 });
            let hit = Rect::from_center_size(head, Vec2::splat(2.0 * r));
            painter.line_segment([at, head], Stroke::new(2.0_f32, fill));
            painter.circle_filled(at, 3.0, fill);
            painter.circle(head, r, fill, Stroke::new(1.5_f32, Color32::WHITE));
            let font = egui::FontId::proportional(12.0);
            let mid = egui::Align2::CENTER_CENTER;
            painter.text(head, mid, t.number, font, Color32::WHITE);
            let resp = ui.interact(
                hit,
                ui.scope_id().with(("comment", &t.id)),
                egui::Sense::click(),
            );
            if !self.team_busy() && (resp.on_hover_text(format!("{}: {}", t.who, t.text))).clicked()
            {
                clicked = Some(t.clone());
            }
            if let Some(v) = t.view.as_ref().filter(|_| on) {
                if v.is(&self.camera) {
                    t.marks.iter().for_each(|m| draw_mark(&painter, rect, m));
                }
            }
        }
        // (one with no place on a body has its drawing all the same)
        let free = |t: &&Talk| t.at.is_none() && self.team.picked.as_ref() == Some(&t.id);
        if let Some(t) = now.talks.iter().find(free) {
            if t.view.as_ref().is_some_and(|v| v.is(&self.camera)) {
                t.marks.iter().for_each(|m| draw_mark(&painter, rect, m));
            }
        }
        if let Some(d) = &self.team.draft {
            if d.view.as_ref().is_none_or(|v| v.is(&self.camera)) {
                (d.marks.iter().chain(&d.drawing)).for_each(|m| draw_mark(&painter, rect, m));
            }
            if let Some(at) = d.at.as_ref().and_then(|p| self.pin_on_screen(rect, p)) {
                painter.circle(at, 6.0, pal.accent, Stroke::new(1.5_f32, Color32::WHITE));
            }
        }
        if let Some(t) = clicked {
            self.view_of_talk(&t);
        }
    }

    /// File ▸ Working together.
    pub(super) fn team_ui(&mut self, ctx: &egui::Context) {
        self.save_question_ui(ctx);
        if !self.team.open {
            return;
        }
        let now = self.team_now();
        let talks = now.as_ref().map(|n| n.talks.clone()).unwrap_or_default();
        let listed: Vec<Talk> = self.talks_shown(&talks).into_iter().cloned().collect();
        let (mut open, mut ask) = (true, None);
        let camera = self.camera.clone();
        let steps = self.settings.approval.clone();
        let s = &mut self.team;
        ui::task_window(tr("Working together"))
            .open(&mut open)
            .show(ctx, |ui| {
                let Some(now) = &now else {
                    ui.label(tr("Comments, the approval and who has the project open are kept beside its file, so that everybody who can open it sees them. Save the project first."));
                    return;
                };
                if ui::section(ui, tr("Comments and answers")) {
                    match &mut s.draft {
                        Some(d) => draft_ui(ui, d, &camera, &mut ask),
                        None => {
                            if ui.button(tr("New comment")).clicked() {
                                ask = Some(Ask::New);
                            }
                        }
                    }
                    let done = talks.iter().filter(|t| t.done.is_some()).count();
                    if done > 0 {
                        ui.checkbox(&mut s.all, tf!("Also the {} that are done", done));
                    }
                    for t in listed.iter().rev() {
                        let on = s.picked.as_ref() == Some(&t.id);
                        talk_ui(ui, t, on, &mut s.reply, &mut ask);
                    }
                }
                if ui::section(ui, tr("Approval")) {
                    approval_ui(ui, &steps, &mut s.note, &mut ask);
                }
                if ui::section(ui, tr("Who has it open")) {
                    holder_ui(ui, now, &mut s.name, &mut ask);
                }
            });
        if !open {
            self.team.open = false;
            self.team.draft = None;
        }
        match ask {
            None | Some(Ask::Load) => {}
            Some(Ask::New) => self.begin_comment(),
            Some(Ask::Drop) => self.team.draft = None,
            Some(Ask::Add) => self.add_comment(),
            Some(Ask::Pick(id)) => {
                if let Some(t) = talks.iter().find(|t| t.id == id) {
                    self.view_of_talk(t);
                }
            }
            Some(Ask::Say(what, about)) => self.say(what, Some(about)),
            Some(Ask::Step(state)) => {
                let note = std::mem::take(&mut self.team.note);
                if let Err(e) = self.approval_step(state, &note) {
                    self.status = tf!("The step was not taken: {}", crate::i18n::tr_said(&e));
                    self.team.note = note;
                }
            }
            Some(Ask::Take) => self.take_project_over(),
        }
    }

    fn say(&mut self, what: What, about: Option<String>) {
        let Some(w) = &self.team.watch else {
            return;
        };
        match w.say(what, about) {
            Ok(id) => {
                if self.team.picked.is_none() {
                    self.team.picked = Some(id);
                }
                self.team.reply.clear();
            }
            Err(e) => self.status = tf!("The comment could not be written: {}", e),
        }
    }

    /// The demo's project at `path`: two people's comments on it, and what `what` says.
    pub(super) fn demo_comments(&mut self, path: &Path, what: &str) {
        self.save_to(path.to_path_buf());
        if what == "team-held" || what == "team-newer" || what == "team-ask" {
            hold::pretend(path, "Ada", "ADA-PC");
        }
        self.fit_view();
        (self.fit_pending, self.was_empty) = (false, false);
        self.camera.orbit(60.0, 20.0);
        let Some(b) = self.bodies.first() else {
            return;
        };
        let (id, at) = (b.id, hold::now());
        let Some((lo, hi)) = (self.cache.get(id)).and_then(|c| c.mesh.bounds()) else {
            return;
        };
        let pin = |x: f64, y: f64| Pin {
            body: id,
            point: [lo.x + x * (hi.x - lo.x), lo.y + y * (hi.y - lo.y), hi.z],
        };
        let mark = |form, color, at: Vec<[f32; 2]>, text: &str| Mark {
            form,
            color,
            at,
            text: text.into(),
        };
        let mut f = crate::remarks::Folder::of(path);
        let marks = vec![
            mark(Form::Ellipse, 0, vec![[-0.14, 0.02], [0.12, 0.2]], ""),
            mark(Form::Arrow, 0, vec![[0.34, 0.33], [0.11, 0.17]], ""),
            mark(Form::Text, 0, vec![[0.3, 0.39]], "R 4 → R 6"),
        ];
        let first = What::Comment {
            text: tr("The corner needs a larger radius: the cutter is 12 mm.").into(),
            at: Some(pin(0.5, 0.5)),
            view: Some(View::of(&self.camera)),
            marks,
        };
        let first = f.say(first, None, "Ada", at - 7400).ok();
        let answer = tr("Done, please look again.").to_string();
        let _ = f.say(What::Reply { text: answer }, first.clone(), "Bo", at - 600);
        let second = What::Comment {
            text: tr("Which material?").into(),
            at: Some(pin(0.1, 0.15)),
            view: None,
            marks: Vec::new(),
        };
        let _ = f.say(second, None, "Bo", at - 90_000);
        self.team.picked = first;
        self.team.open = true;
        if what == "team-newer" {
            let text = std::fs::read_to_string(path).unwrap_or_default();
            let _ = std::fs::write(path, text + "\n");
        }
        if what == "team-review" {
            for (state, who, when) in [
                (State::ForReview, "Bo", 172_800),
                (State::InWork, "Ada", 90_000),
                (State::ForReview, "Bo", 3000),
            ] {
                let step = Step {
                    state,
                    who: who.into(),
                    when: at - when,
                    note: String::new(),
                    revision: None,
                    changed: false,
                };
                let _ = approval::step(&mut self.settings, step);
            }
        }
        if what == "team-draft" {
            self.begin_comment();
        }
        if let Some(w) = &self.team.watch {
            w.with(|d| {
                d.look();
            });
        }
        if what == "team-ask" {
            self.save_to(path.to_path_buf());
        }
    }

    pub(super) fn add_comment(&mut self) {
        let Some(d) = self.team.draft.take() else {
            return;
        };
        let view = d.view.unwrap_or_else(|| View::of(&self.camera));
        let what = What::Comment {
            text: d.text.trim().to_string(),
            at: d.at,
            view: Some(view),
            marks: d.marks,
        };
        self.say(what, None);
    }
}

fn draft_ui(
    ui: &mut egui::Ui,
    d: &mut Draft,
    camera: &crate::camera::Camera,
    ask: &mut Option<Ask>,
) {
    let field = egui::TextEdit::multiline(&mut d.text)
        .desired_rows(3)
        .desired_width(f32::INFINITY)
        .hint_text(tr("What should be looked at or changed?"));
    ui.add(field);
    ui.horizontal(|ui| {
        let t = match (d.pointing, d.at) {
            (true, _) => tr("Click the place on the model"),
            (_, Some(_)) => tr("It has a place on the model"),
            _ => tr("Give it a place on the model"),
        };
        if ui.selectable_label(d.pointing, t).clicked() {
            d.pointing = !d.pointing;
            d.form = None;
        }
    });
    ui.horizontal(|ui| {
        for f in FORMS {
            let (icon, tip) = form_icon(f);
            let on = d.form == Some(f);
            if (icons::button(ui, icon, None, 22.0, on, true).on_hover_text(tr(tip))).clicked() {
                d.form = (!on).then_some(f);
                d.pointing = false;
            }
        }
        let some = !d.marks.is_empty();
        let undo = icons::button(ui, Icon::Undo, None, 20.0, false, some);
        if undo.on_hover_text(tr("Take the last mark back")).clicked() {
            d.marks.pop();
            if d.marks.is_empty() {
                d.view = None;
            }
        }
    });
    ui.horizontal(|ui| {
        for k in 0..COLORS.len() as u8 {
            let (r, resp) = ui.allocate_exact_size(Vec2::splat(18.0), egui::Sense::click());
            ui.painter().circle_filled(r.center(), 6.5, color_of(k));
            if k == d.color {
                let st = Stroke::new(1.5_f32, ui.visuals().text_color());
                ui.painter().circle_stroke(r.center(), 8.5, st);
            }
            if resp.clicked() {
                d.color = k;
            }
        }
    });
    if d.form == Some(Form::Text) {
        let hint = tr("Write it here, then click its place in the view");
        ui.add(egui::TextEdit::singleline(&mut d.words).hint_text(hint));
    } else if d.form.is_some() {
        ui.weak(tr(
            "Drag over the view to draw. It is kept with the view as it is now.",
        ));
    }
    if d.view.as_ref().is_some_and(|v| !v.is(camera)) {
        ui.weak(tr(
            "What you drew belongs to the view it was drawn in; it is shown there.",
        ));
    }
    ui.horizontal(|ui| {
        let some = !d.text.trim().is_empty() || !d.marks.is_empty();
        if ui
            .add_enabled(some, egui::Button::new(tr("Add the comment")))
            .clicked()
        {
            *ask = Some(Ask::Add);
        }
        if ui.button(tr("Cancel")).clicked() {
            *ask = Some(Ask::Drop);
        }
    });
}

fn talk_ui(ui: &mut egui::Ui, t: &Talk, on: bool, reply: &mut String, ask: &mut Option<Ask>) {
    let pal = ui::palette(ui.ctx());
    let frame = egui::Frame::new()
        .fill(if on { pal.accent_soft } else { pal.surface })
        .corner_radius(6.0)
        .inner_margin(8.0);
    ui.add_space(4.0);
    let r = frame.show(ui, |ui| {
        ui.set_width(ui.available_width());
        ui.horizontal(|ui| {
            ui.strong(format!("{}  {}", t.number, t.who));
            ui.weak(ago(t.when));
            if let Some((who, when)) = &t.done {
                ui::badge(ui, tr("done")).on_hover_text(format!("{who} · {}", ago(*when)));
            }
        });
        let text = egui::Label::new(if t.text.is_empty() {
            tr("(drawn over the view)")
        } else {
            &t.text
        });
        ui.add(text.wrap());
        for r in &t.replies {
            ui.horizontal_wrapped(|ui| {
                ui.strong(&r.who);
                ui.weak(ago(r.when));
                ui.label(&r.text);
            });
        }
        if !on {
            return;
        }
        let field = egui::TextEdit::singleline(reply)
            .desired_width(f32::INFINITY)
            .hint_text(tr("Answer"));
        let enter = ui.add(field).lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
        ui.horizontal(|ui| {
            let some = !reply.trim().is_empty();
            let b = ui.add_enabled(some, egui::Button::new(tr("Answer")));
            if some && (b.clicked() || enter) {
                let text = reply.trim().to_string();
                *ask = Some(Ask::Say(What::Reply { text }, t.id.clone()));
            }
            let (name, what) = match t.done {
                None => (tr("Mark as done"), What::Done),
                Some(_) => (tr("Not done after all"), What::Again),
            };
            if ui.button(name).clicked() {
                *ask = Some(Ask::Say(what, t.id.clone()));
            }
            let size = 20.0;
            let own = t.who == hold::name();
            let away = icons::button(ui, Icon::Trash, None, size, false, own);
            if own && away.on_hover_text(tr("Take the comment back")).clicked() {
                *ask = Some(Ask::Say(What::Gone, t.id.clone()));
            }
        });
    });
    let whole = r.response.interact(egui::Sense::click());
    if !on && whole.clicked() {
        *ask = Some(Ask::Pick(t.id.clone()));
    }
}

fn approval_ui(ui: &mut egui::Ui, steps: &[Step], note: &mut String, ask: &mut Option<Ask>) {
    let state = approval::state(steps);
    ui.horizontal(|ui| {
        ui.label(tr("The project is"));
        ui::badge(ui, tr(state.name()));
    });
    let field = egui::TextEdit::singleline(note)
        .desired_width(f32::INFINITY)
        .hint_text(tr("Note (may stay empty)"));
    ui.add(field);
    ui.horizontal_wrapped(|ui| {
        for (to, name) in state.next() {
            let b = ui.button(tr(name));
            let b = match to {
                State::Approved => b.on_hover_text(tr("Saves the project, keeps it as a revision and writes your name and the day in the title blocks of its drawings")),
                _ => b.on_hover_text(tr("Saves the project with this step")),
            };
            if b.clicked() {
                *ask = Some(Ask::Step(*to));
            }
        }
    });
    for s in steps.iter().rev() {
        ui.horizontal_wrapped(|ui| {
            ui.strong(tr(s.state.name()));
            ui.label(&s.who);
            ui.weak(ago(s.when));
            if s.changed {
                ui.weak(tr("changed after its approval"));
            }
            if let Some(r) = s.revision {
                ui.weak(tf!("revision {}", r));
            }
        });
        if !s.note.is_empty() {
            ui.label(format!("    {}", s.note));
        }
    }
}

fn holder_ui(ui: &mut egui::Ui, now: &Now, name: &mut Option<String>, ask: &mut Option<Ask>) {
    let mut take = false;
    match &now.hold {
        Hold::Mine => {
            ui.label(tr("You. Others who open it are told so."));
        }
        Hold::Theirs { by, .. } => {
            ui.label(format!("{} · {} · {}", by.who, by.machine, ago(by.since)));
            take = ui.button(tr("Take it over")).clicked();
        }
        Hold::Free(_) => {
            ui.label(tr("Nobody else any more."));
        }
        Hold::Protected => {
            ui.label(tr(
                "You, to look at: its file or folder is write-protected.",
            ));
        }
        Hold::Off => {
            ui.label(tr("You. Others are not told."));
        }
    }
    if take {
        *ask = Some(Ask::Take);
    }
    ui::rows(ui, "team name", |ui| {
        ui::named(ui, tr("Your name"));
        let text = name.get_or_insert_with(hold::name);
        let r = ui.add(egui::TextEdit::singleline(text).desired_width(150.0));
        if r.on_hover_text(tr("Written with your comments, approvals and in the notice that you have a project open, beside the project's file. It is sent nowhere.")).lost_focus() {
            hold::set_name(text);
            *name = None;
        }
        ui.end_row();
    });
    let mut told = hold::told();
    if ui
        .checkbox(&mut told, tr("Tell others which projects are open here"))
        .on_hover_text(tr(
            "By a small file beside the project while it is open. From the next project opened on.",
        ))
        .changed()
    {
        hold::set_told(told);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Geometry;

    fn window(dir: &Path) -> NurbixApp {
        let ctx = egui::Context::default();
        let mut app = NurbixApp::empty(&ctx, String::new(), 0);
        app.autosave = crate::autosave::Session::start(&dir.join("autosave")).ok();
        app
    }

    fn look(app: &NurbixApp) -> Now {
        let w = app
            .team
            .watch
            .as_ref()
            .expect("a project that is looked after");
        w.with(|d| {
            d.look();
        })
    }

    #[test]
    fn nobody_loses_what_somebody_else_saved() {
        let dir = std::env::temp_dir().join(format!("nurbix-windows-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("plate.nbx");
        let block = |app: &mut NurbixApp, sx: f64| {
            let geom = Geometry::Box {
                sx,
                sy: 20.0,
                sz: 5.0,
            };
            app.add(geom, [0.0; 3]);
            app.dirty = true;
        };
        let why = |app: &NurbixApp| app.team.question.as_ref().map(|q| q.why.clone());
        let mut a = window(&dir);
        block(&mut a, 40.0);
        assert!(a.save_to(path.clone()));
        let mut b = window(&dir);
        b.open_project_path(&path);
        assert!(matches!(look(&b).hold, Hold::Theirs { by, .. } if by.is_here()));
        block(&mut b, 8.0);
        assert!(!b.save_to(path.clone()) && b.dirty);
        assert!(matches!(why(&b), Some(Why::Theirs(_))));
        // the first one closes it: the other may save
        a.end(false);
        assert!(b.save_to(path.clone()) && !b.dirty);
        // two windows after all: what the other saved is asked about, and kept
        let mut c = window(&dir);
        c.open_project_path(&path);
        block(&mut b, 9.0);
        assert!(b.save_to(path.clone()));
        let theirs = std::fs::read_to_string(&path).unwrap();
        block(&mut c, 3.0);
        c.team.agreed[0] = true;
        assert!(!c.save_to(path.clone()));
        assert!(matches!(why(&c), Some(Why::Newer(_))), "{:?}", why(&c));
        c.team.agreed[1] = true;
        assert!(c.save_to(path.clone()));
        assert_eq!(crate::revisions::text_of(&path, 1).unwrap(), theirs);
        assert!(matches!(look(&b).hold, Hold::Theirs { lost: true, .. }));
        assert!(look(&b).newer.is_some());
        // approved: as a revision, with the title blocks; a change is asked about first
        c.approval_step(State::ForReview, "").unwrap();
        assert!(c.approval_step(State::Obsolete, "").is_err());
        c.approval_step(State::Approved, "as agreed").unwrap();
        let of = |k| crate::revisions::text_of(&path, k).unwrap();
        assert_eq!(of(2), std::fs::read_to_string(&path).unwrap());
        assert_eq!(c.settings.approval.last().unwrap().revision, Some(2));
        assert!(c.save_to(path.clone()));
        block(&mut c, 2.0);
        assert!(!c.save_to(path.clone()));
        assert!(matches!(why(&c), Some(Why::Approved(_))));
        // (a copy of it is another project, in work)
        assert!(c.save_to(dir.join("copy.nbx")));
        assert_eq!(approval::state(&c.settings.approval), State::InWork);
        drop((b, c));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_mark_is_kept_in_parts_of_the_view() {
        let small = Rect::from_min_size(pos2(200.0, 100.0), Vec2::new(900.0, 600.0));
        let large = Rect::from_min_size(pos2(0.0, 40.0), Vec2::new(1800.0, 1200.0));
        let p = in_view(small, pos2(350.0, 250.0));
        assert!((on_screen(small, p) - pos2(350.0, 250.0)).length() < 0.2);
        let d = on_screen(large, p) - large.center();
        assert!((d - (pos2(350.0, 250.0) - small.center()) * 2.0).length() < 0.4);
    }
}
