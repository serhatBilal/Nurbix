//! View ▸ Make a film: the scenes of a film of the model (see [`crate::film`]), seen in the
//! view as the camera will have them, and the film written to a file in the background.

use super::NurbixApp;
use crate::camera::Camera;
use crate::film::{framed, Cast, Film, Moment, Reel, Scene, Seen, Way, What};
use crate::i18n::{tf, tr, tr_said};
use crate::mechanism::Outcome;
use crate::model::{refresh_cache, world_bounds, Body};
use crate::offscreen::Card;
use crate::ui;
use crate::ui::icons::{self, Icon};
use eframe::egui::{self, Color32, Rect, Stroke};
use nurbix_nurbs::Vec3;
use std::path::PathBuf;
use std::sync::mpsc::{Receiver, TryRecvError};
use std::sync::Arc;

/// A film being made.
struct Job {
    rx: Receiver<Result<(u64, f64), String>>,
    path: PathBuf,
    frames: usize,
}

#[derive(Default)]
pub struct FilmState {
    pub open: bool,
    /// The moment looked at, in seconds, and whether the view shows it.
    at: f64,
    shown: bool,
    playing: bool,
    /// The view goes where the film's camera is, until it is taken elsewhere by hand; this is
    /// where the film last had it.
    led: Option<Seen>,
    /// The view before it was led, to go back to.
    before: Option<Camera>,
    /// The motion, if it is worked out, and the bounds of all of it.
    motion: Option<Arc<Outcome>>,
    wide: Option<(Vec3, Vec3)>,
    job: Option<Job>,
    said: Option<String>,
    /// The window's graphics card.
    pub card: Option<Card>,
    /// [`crate::doc::Settings::film`] as the last undo step left it.
    pub rest: Option<Film>,
}

enum Ask {
    /// The film's first view, or a scene's, is what is seen now.
    Begin,
    Goal(usize),
    Work,
    Make,
    Stop,
    Close,
}

/// How high the film's picture is in a view `aspect` wide, as a share of the view's height.
fn share(film: &Film, aspect: f64) -> f64 {
    let own = film.size[0] as f64 / film.size[1].max(1) as f64;
    (aspect / own).min(1.0)
}

/// `fov` made `by` times as high on the screen.
fn scaled(fov: f64, by: f64) -> f64 {
    2.0 * ((0.5 * fov).tan() * by).atan()
}

impl NurbixApp {
    fn film_now(&self) -> Film {
        self.settings.film.clone().unwrap_or_default()
    }

    pub(super) fn film_shown(&self) -> bool {
        self.film.open && self.film.shown
    }

    /// The film's moment, when the view shows it.
    fn film_moment(&self) -> Option<Moment> {
        if !self.film_shown() {
            return None;
        }
        let of = self.settings.film.as_ref();
        let usual = Film::default();
        let steps = self.settings.drawing.exploded.steps.len();
        let motion = self.film.motion.as_ref().map_or(0.0, |m| m.seconds());
        let from = Seen::of(self.film.before.as_ref().unwrap_or(&self.camera));
        Some(of.unwrap_or(&usual).at(self.film.at, from, steps, motion))
    }

    /// The bodies as the film has them; `None` when the view does not show it.
    pub(super) fn film_bodies(&self) -> Option<Vec<Body>> {
        let m = self.film_moment()?;
        let mut out = self.bodies.to_vec();
        if let (Some(o), Some(t)) = (&self.film.motion, m.moved) {
            o.pose(&mut out, t);
        }
        crate::explode::apart(&mut out, &self.settings.drawing.exploded, m.apart);
        Some(out)
    }

    /// How far it is apart in the film shown.
    pub(super) fn film_apart(&self) -> Option<f64> {
        self.film_moment().map(|m| m.apart)
    }

    /// Puts the view's camera where the film has it, in a view `aspect` times as wide as high;
    /// lets go of it when it was moved by hand.
    pub(super) fn film_lead(&mut self, aspect: f64) {
        let Some(led) = self.film.led else { return };
        if led != Seen::of(&self.camera) {
            (self.film.led, self.film.playing) = (None, false);
            return;
        }
        let (Some(m), Some(bodies)) = (self.film_moment(), self.film_bodies()) else {
            return;
        };
        let film = self.film_now().sound();
        let now = world_bounds(&bodies, &self.cache, true);
        let own = film.size[0] as f64 / film.size[1] as f64;
        let mut c = framed(m.seen, film.whole, now, self.film.wide, own);
        c.fov_y = scaled(c.fov_y, 1.0 / share(&film, aspect));
        self.film.led = Some(Seen::of(&c));
        self.camera = c;
    }

    /// Begins to show the film in the view.
    fn film_show(&mut self) {
        if self.film.led.is_none() {
            self.film.before.get_or_insert_with(|| self.camera.clone());
            self.film.led = Some(Seen::of(&self.camera));
        }
        self.film.shown = true;
        self.upload_pending = true;
    }

    /// The view as it was before, the bodies at their places.
    fn film_hide(&mut self) {
        if let Some(c) = self.film.before.take() {
            match self.film.led.is_some() {
                true => self.camera = c,
                // (where it was taken by hand it stays)
                false => self.camera.fov_y = c.fov_y,
            }
        }
        (self.film.shown, self.film.playing, self.film.led) = (false, false, None);
        self.upload_pending = true;
    }

    /// What is seen now, within the film's frame.
    fn film_seen(&self) -> Seen {
        let film = self.film_now();
        let mut c = self.camera.clone();
        c.fov_y = scaled(c.fov_y, share(&film, self.view_aspect));
        Seen::of(&c)
    }

    fn film_tick(&mut self, ctx: &egui::Context) {
        let motion = match self.film_now().moves() {
            true => self.motion_ready(),
            false => None,
        };
        let same = match (&motion, &self.film.motion) {
            (Some(a), Some(b)) => Arc::ptr_eq(a, b),
            (a, b) => a.is_none() && b.is_none(),
        };
        if !same {
            let wide = motion
                .as_ref()
                .and_then(|m| crate::film::reach(m, &self.bodies, &self.cache));
            (self.film.motion, self.film.wide) = (motion, wide);
            self.upload_pending = true;
        }
        if self.film.playing {
            let end = self.film_now().seconds();
            self.film.at += ctx.input(|i| i.stable_dt).min(0.1) as f64;
            if self.film.at >= end {
                (self.film.at, self.film.playing) = (end, false);
            }
            self.upload_pending = true;
            ctx.request_repaint();
        }
        let Some(job) = &self.film.job else { return };
        match job.rx.try_recv() {
            Ok(Ok((bytes, secs))) => {
                let size = format!("{:.1}", bytes as f64 / 1e6);
                self.status = match bytes {
                    0 => tf!("{} pictures written in {:.1} s", job.frames, secs),
                    _ => tf!(
                        "Film of {} frames written to {}: {} MB, in {:.1} s",
                        job.frames,
                        job.path.display(),
                        size,
                        secs
                    ),
                };
                self.film.job = None;
            }
            Ok(Err(e)) => {
                self.film.said = Some(match e.as_str() {
                    "internal" => tf!(
                        "{}: internal error (see Help ▸ Report a problem)",
                        tr("Film")
                    ),
                    e => tr_said(e),
                });
                self.film.job = None;
            }
            Err(TryRecvError::Empty) => {}
            Err(_) => self.film.job = None,
        }
    }

    /// Writes the film to `path` in the background.
    pub(super) fn film_make(&mut self, path: PathBuf) {
        if !self.work.inline && !self.cache.holds(&self.bodies) {
            self.when_built(move |app: &mut Self| app.film_make(path));
            return;
        }
        if self.work.running(super::work::FILM) {
            return;
        }
        refresh_cache(&self.bodies, &mut self.cache);
        let film = self.film_now();
        let frames = film.sound().frames();
        let (bodies, cache) = self.model_copy();
        let exploded = self.settings.drawing.exploded.clone();
        let study = self.settings.motion.clone();
        let vars = crate::family::values(&self.settings, self.settings.active).unwrap_or_default();
        let setup = self.render_setup();
        let card = self.film.card.clone();
        let motion = self.film.motion.clone();
        let from = match &self.film.before {
            Some(c) => Seen::of(c),
            None => self.film_seen(),
        };
        let pal = self.theme.palette;
        let paper = [pal.view_top, pal.view_bottom]
            .map(|c| [c.r(), c.g(), c.b()].map(|v| f32::from(v) / 255.0));
        let to = path.clone();
        let rx = self.work.spawn(
            super::work::FILM,
            tr("Film").into(),
            move |p| {
                use std::sync::atomic::Ordering::Relaxed;
                let t = std::time::Instant::now();
                let reel = Reel::new(Cast {
                    film: &film,
                    bodies: &bodies,
                    cache: &cache,
                    exploded: &exploded,
                    motion,
                    study: study.as_ref(),
                    vars: &vars,
                    from,
                    setup: &setup,
                    paper,
                })?;
                p.total.store(frames, Relaxed);
                let bytes = reel.make(&to, card.as_ref(), &|k| p.done.store(k, Relaxed))?;
                Ok((bytes, t.elapsed().as_secs_f64()))
            },
            || Err("internal".into()),
        );
        self.film.said = None;
        self.film.job = Some(Job { rx, path, frames });
    }

    pub(super) fn open_film(&mut self) {
        self.film.open = true;
        if self.settings.film.is_none() {
            // (what there is to be seen is offered first)
            let apart = !self.settings.drawing.exploded.steps.is_empty();
            self.settings.film = Some(match (self.settings.motion.is_some(), apart) {
                (false, true) => ready(What::Apart, 0.0),
                _ => Film::default(),
            });
            self.dirty = true;
        }
    }

    /// The Film window.
    pub(super) fn film_ui(&mut self, ctx: &egui::Context) {
        if !self.film.open {
            return;
        }
        self.film_tick(ctx);
        let was = self.film_now();
        let mut f = was.clone();
        let (mut ask, mut open) = (None, true);
        let steps = self.settings.drawing.exploded.steps.len();
        let moves = self.film.motion.as_ref().map(|m| m.seconds());
        let studied = self.settings.motion.is_some();
        let busy = self.film.job.is_some();
        let (mut at, mut play) = (self.film.at.min(f.seconds()), self.film.playing);
        let mut touched = false;
        let lost = self.film.shown && self.film.led.is_none();
        let said = self.film.said.clone();
        ui::task_window(tr("Film")).open(&mut open).show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Start with"));
                if ui.button(tr("Going round")).clicked() {
                    f.scenes = Film::default().scenes;
                }
                let b = ui.add_enabled(steps > 0, egui::Button::new(tr("Apart and together")));
                if b.on_disabled_hover_text(tr(
                    "nothing says how it comes apart: make the steps in Assembly ▸ Exploded view",
                ))
                .clicked()
                {
                    f.scenes = ready(What::Apart, 0.0).scenes;
                }
                let b = ui.add_enabled(studied, egui::Button::new(tr("The motion")));
                if b.on_disabled_hover_text(tr(
                    "nothing says how it moves: set the motion up in Assembly ▸ Motion simulation",
                ))
                .clicked()
                {
                    f.scenes = ready(What::Moves, moves.unwrap_or(5.0)).scenes;
                }
            });
            ui.separator();
            scenes_ui(ui, &mut f, moves, &mut ask);
            if f.moves() && moves.is_none() && studied {
                ui.horizontal_wrapped(|ui| {
                    ui.weak(tr(
                        "The motion is not worked out: it is when the film is made.",
                    ));
                    if ui.button(tr("Work out now")).clicked() {
                        ask = Some(Ask::Work);
                    }
                });
            }
            ui.separator();
            ui.horizontal(|ui| {
                let r = ui::play_button(ui, false, play);
                if r.on_hover_text(tr("Play or stop")).clicked() {
                    if !play && at >= f.seconds() {
                        at = 0.0;
                    }
                    play = !play;
                    touched = play;
                }
                ui.monospace(format!("{at:.1} / {:.1} s", f.seconds()));
                ui.spacing_mut().slider_width = (ui.available_width() - 12.0).max(60.0);
                let all = 0.0..=f.seconds().max(1e-9);
                let r = ui.add(egui::Slider::new(&mut at, all).show_value(false));
                if r.changed() {
                    (play, touched) = (false, true);
                }
            });
            if lost {
                ui.weak(tr(
                    "The view was moved by hand: play on to see the film's own.",
                ));
            }
            camera_ui(ui, &mut f, &mut ask);
            picture_ui(ui, &mut f);
            ui.separator();
            ui.horizontal(|ui| {
                if busy {
                    if ui.button(tr("Stop making")).clicked() {
                        ask = Some(Ask::Stop);
                    }
                    ui.spinner();
                } else if ui
                    .add_enabled(
                        !f.scenes.is_empty(),
                        egui::Button::new(tr("Make the film…")),
                    )
                    .clicked()
                {
                    ask = Some(Ask::Make);
                }
                if ui.button(tr("Close")).clicked() {
                    ask = Some(Ask::Close);
                }
                ui.weak(tf!("{} frames", f.sound().frames()));
            });
            if let Some(e) = &said {
                ui.colored_label(ui::palette(ui.ctx()).danger, e);
            }
        });
        if f != was {
            self.settings.film = Some(f);
            self.dirty = true;
            self.upload_pending |= self.film.shown;
        }
        (self.film.at, self.film.playing) = (at, play);
        if touched {
            self.film_show();
        }
        if !open {
            ask = Some(Ask::Close);
        }
        if let Some(a) = ask {
            self.film_do(a);
        }
    }

    fn film_do(&mut self, a: Ask) {
        match a {
            Ask::Begin => {
                let mut f = self.film_now();
                f.from = Some(self.film_seen());
                self.settings.film = Some(f);
                self.dirty = true;
            }
            Ask::Goal(k) => {
                let (mut f, now) = (self.film_now(), self.film_seen());
                if let Some(s) = f.scenes.get_mut(k) {
                    s.way = Way::To(now);
                }
                self.settings.film = Some(f);
                self.dirty = true;
            }
            Ask::Work => self.moving_work(),
            Ask::Stop => {
                self.work.stop(super::work::FILM);
                self.film.job = None;
            }
            Ask::Close => {
                self.film_hide();
                self.film.open = false;
            }
            Ask::Make => {
                let mut ask = rfd::FileDialog::new();
                for (name, ending) in [
                    (tr("MP4 film"), "mp4"),
                    (tr("AVI film"), "avi"),
                    (tr("Moving GIF"), "gif"),
                    (tr("PNG pictures, one a frame"), "png"),
                ] {
                    ask = ask.add_filter(name, &[ending]);
                }
                if let Some(mut path) = ask.set_file_name("film.mp4").save_file() {
                    if crate::video::Kind::of(&path).is_none() {
                        path.set_extension("mp4");
                    }
                    self.film_make(path);
                }
            }
        }
    }

    /// What of the view is in the film's picture.
    pub(super) fn draw_film(&self, ui: &egui::Ui, rect: Rect) {
        if !self.film.open {
            return;
        }
        let film = self.film_now();
        let high = share(&film, f64::from(rect.width() / rect.height().max(1.0))) as f32;
        let own = film.size[0] as f32 / film.size[1].max(1) as f32;
        let size = egui::vec2(rect.height() * high * own, rect.height() * high);
        let inside = Rect::from_center_size(rect.center(), size);
        let painter = ui.painter_at(rect);
        let shade = Color32::from_black_alpha(70);
        for (a, b) in [
            (rect.min, egui::pos2(rect.right(), inside.top())),
            (egui::pos2(rect.left(), inside.bottom()), rect.max),
            (
                egui::pos2(rect.left(), inside.top()),
                egui::pos2(inside.left(), inside.bottom()),
            ),
            (
                egui::pos2(inside.right(), inside.top()),
                egui::pos2(rect.right(), inside.bottom()),
            ),
        ] {
            painter.rect_filled(Rect::from_min_max(a, b), 0.0, shade);
        }
        let line = Stroke::new(1.0, ui::palette(ui.ctx()).accent);
        painter.rect_stroke(inside, 0.0, line, egui::StrokeKind::Inside);
    }

    /// The film at a moment, for the demo scenes.
    pub(super) fn film_demo(&mut self, scenes: Vec<Scene>, at: f64) {
        self.settings.film = Some(Film {
            scenes,
            ..Film::default()
        });
        self.film.open = true;
        self.film.at = at;
        self.film_show();
    }
}

/// A film to start with.
fn ready(what: What, seconds: f64) -> Film {
    let scene = |what, way, seconds| Scene { what, way, seconds };
    Film {
        scenes: match what {
            What::Moves => vec![scene(What::Moves, Way::Stands, seconds)],
            _ => vec![
                scene(What::Apart, Way::Round(60.0), 4.0),
                scene(What::Stands, Way::Round(180.0), 4.0),
                scene(What::Together, Way::Round(120.0), 4.0),
            ],
        },
        ..Film::default()
    }
}

fn scenes_ui(ui: &mut egui::Ui, f: &mut Film, moves: Option<f64>, ask: &mut Option<Ask>) {
    enum Do {
        Delete(usize),
        Up(usize),
    }
    let mut todo = None;
    let whats = [
        (What::Stands, tr("stays as it is")),
        (What::Apart, tr("comes apart")),
        (What::Together, tr("goes together")),
        (What::Moves, tr("moves")),
    ];
    for (k, s) in f.scenes.iter_mut().enumerate() {
        ui.push_id(k, |ui| {
            ui.horizontal(|ui| {
                ui.strong(tf!("Scene {}", k + 1));
                let down = egui::Layout::right_to_left(egui::Align::Center);
                ui.with_layout(down, |ui| {
                    let r = icons::button(ui, Icon::Cross, None, 13.0, false, true);
                    if r.on_hover_text(tr("Delete")).clicked() {
                        todo = Some(Do::Delete(k));
                    }
                    let r = icons::button(ui, Icon::Up, None, 13.0, false, k > 0);
                    if k > 0 && r.on_hover_text(tr("Earlier")).clicked() {
                        todo = Some(Do::Up(k));
                    }
                    let d = egui::DragValue::new(&mut s.seconds);
                    ui.add(d.range(0.1..=600.0).speed(0.05).suffix(" s"));
                });
            });
            ui::rows(ui, "scene", |ui| {
                ui::named(ui, tr("The model"));
                let name = whats.iter().find(|w| w.0 == s.what).map_or("", |w| w.1);
                ui::list(ui, "what", 170.0)
                    .selected_text(name)
                    .show_ui(ui, |ui| {
                        for (w, name) in whats {
                            let r = ui.selectable_value(&mut s.what, w, name);
                            if let (true, What::Moves, Some(t)) = (r.clicked(), w, moves) {
                                s.seconds = t.clamp(0.1, 600.0);
                            }
                        }
                    });
                ui.end_row();
                ui::named(ui, tr("The camera"));
                let name = match s.way {
                    Way::Stands => tr("stands"),
                    Way::Round(_) => tr("goes round it"),
                    Way::To(_) => tr("goes to another view"),
                };
                ui::list(ui, "way", 170.0)
                    .selected_text(name)
                    .show_ui(ui, |ui| {
                        let on = |w: &Way| std::mem::discriminant(w);
                        let now = on(&s.way);
                        let mut pick = |ui: &mut egui::Ui, w: Way, name: &str| {
                            let same = now == on(&w);
                            if ui.selectable_label(same, name).clicked() && !same {
                                s.way = w;
                            }
                        };
                        pick(ui, Way::Stands, tr("stands"));
                        pick(ui, Way::Round(180.0), tr("goes round it"));
                        let to = matches!(s.way, Way::To(_));
                        let r = ui.selectable_label(to, tr("goes to the view there is now"));
                        if r.clicked() {
                            *ask = Some(Ask::Goal(k));
                        }
                    });
                ui.end_row();
                match &mut s.way {
                    Way::Round(a) => {
                        ui::named(ui, tr("By"));
                        ui.add(egui::DragValue::new(a).speed(1.0).suffix("°"));
                        ui.end_row();
                    }
                    Way::To(_) => {
                        ui.label("");
                        if ui.button(tr("Take the view there is now")).clicked() {
                            *ask = Some(Ask::Goal(k));
                        }
                        ui.end_row();
                    }
                    Way::Stands => {}
                }
            });
        });
        ui.add_space(4.0);
    }
    match todo {
        Some(Do::Delete(k)) => {
            f.scenes.remove(k);
        }
        Some(Do::Up(k)) => f.scenes.swap(k, k - 1),
        None => {}
    }
    if ui.button(tr("+ Scene")).clicked() {
        f.scenes.push(Scene::default());
    }
}

fn camera_ui(ui: &mut egui::Ui, f: &mut Film, ask: &mut Option<Ask>) {
    if !ui::section(ui, tr("Camera")) {
        return;
    }
    ui.checkbox(&mut f.whole, tr("Keep all of it in the picture"))
        .on_hover_text(tr("as near as it can, however far things come apart"));
    ui.horizontal_wrapped(|ui| {
        let r = ui.button(tr("Begin with the view there is now"));
        if r.clicked() {
            *ask = Some(Ask::Begin);
        }
        if f.from.is_some() && ui.button(tr("Not fixed")).clicked() {
            f.from = None;
        }
    });
}

fn picture_ui(ui: &mut egui::Ui, f: &mut Film) {
    if !ui::section(ui, tr("Picture")) {
        return;
    }
    ui::rows(ui, "film-picture", |ui| {
        ui::named(ui, tr("Made"));
        ui::list(ui, "film-photo", 170.0)
            .selected_text(match f.photo {
                true => tr("as photos"),
                false => tr("as in the view"),
            })
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut f.photo, false, tr("as in the view"));
                ui.selectable_value(&mut f.photo, true, tr("as photos"))
                    .on_hover_text(tr(
                        "in the light and on the floor of View ▸ Render; each frame takes a while",
                    ));
            });
        ui.end_row();
        if f.photo {
            ui::named(ui, tr("Samples per pixel"));
            ui.add(egui::DragValue::new(&mut f.samples).range(1..=1024));
            ui.end_row();
        } else {
            ui::named(ui, tr("Background"));
            let mut own = f.paper.is_some();
            ui.horizontal(|ui| {
                if ui.checkbox(&mut own, tr("one color")).changed() {
                    f.paper = own.then_some([1.0; 3]);
                }
                if let Some(c) = &mut f.paper {
                    ui.color_edit_button_rgb(c);
                }
            });
            ui.end_row();
        }
        let sizes = [
            ("HD", [1280, 720]),
            ("Full HD", [1920, 1080]),
            ("4K", [3840, 2160]),
            ("1 : 1", [1080, 1080]),
            ("9 : 16", [1080, 1920]),
            ("640 × 360", [640, 360]),
        ];
        ui::named(ui, tr("Size (px)"));
        let now = sizes.iter().find(|(_, of)| *of == f.size);
        ui::list(ui, "film-size", 170.0)
            .selected_text(now.map_or(tr("another"), |(n, _)| *n))
            .show_ui(ui, |ui| {
                for (name, of) in sizes {
                    ui.selectable_value(&mut f.size, of, name);
                }
            });
        ui.end_row();
        ui.label("");
        ui.horizontal(|ui| {
            for k in 0..2 {
                if k == 1 {
                    ui.label("×");
                }
                let most = [3840, 2160][k];
                ui.add(egui::DragValue::new(&mut f.size[k]).range(64..=most));
            }
        });
        ui.end_row();
        ui::named(ui, tr("Frames a second"));
        ui.add(egui::DragValue::new(&mut f.rate).range(1..=60));
        ui.end_row();
    });
    if !f.photo {
        ui.checkbox(&mut f.edges, tr("With the edges"));
    }
}
