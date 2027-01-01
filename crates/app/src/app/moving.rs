//! Assembly ▸ Motion simulation: the window of the project's motion study (see
//! [`crate::mechanism`]): what drives, brakes and loads the joints, the motion played in the
//! view with the forces in the joints, and everything over time as curves.

use super::NurbixApp;
use crate::i18n::{tf, tr, tr_said};
use crate::mechanism::{self, figure, Force, Link, Motor, Outcome, Study, Told, Use};
use crate::model::{refresh_cache, Body, Coupling, Mate, MateKind};
use eframe::egui::{self, Color32, RichText};
use nurbix_dynamics::Way;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// A motion worked out: the study and the bodies as they were, and what came out.
struct Shown {
    study: Study,
    bodies: Vec<(u64, u64)>,
    mates: Vec<(u64, f64, Vec<Mate>)>,
    outcome: Arc<Outcome>,
}

/// What of the study is being changed.
#[derive(Clone, Copy, PartialEq)]
enum Part {
    Joint(u64, usize),
    Force(usize),
    Spring(usize),
}

/// The window's state.
pub struct MotionState {
    pub open: bool,
    shown: Option<Shown>,
    part: Option<Part>,
    /// The moment shown, in seconds.
    pub at: f64,
    playing: bool,
    again: bool,
    speed: f64,
    arrows: bool,
    /// The curves drawn: what they are of, and which of its values.
    curves: Vec<(String, &'static str)>,
    /// The moment pointed at in a curve, shown in all of them.
    pointed: Option<f64>,
    /// The study as the last undo step left it.
    pub rest: Option<Study>,
}

impl MotionState {
    /// Whether there is an outcome to look at.
    pub fn worked_out(&self) -> bool {
        self.shown.is_some()
    }
}

impl Default for MotionState {
    fn default() -> Self {
        MotionState {
            open: false,
            shown: None,
            part: None,
            at: 0.0,
            playing: false,
            again: true,
            speed: 1.0,
            arrows: true,
            curves: Vec::new(),
            pointed: None,
            rest: None,
        }
    }
}

enum Do {
    Work,
    Close,
    AddForce(bool),
    AddSpring,
    Drop(Part),
}

fn value(ui: &mut egui::Ui, label: &str, v: &mut f64, speed: f64, range: [f64; 2]) {
    crate::ui::named(ui, label);
    number(ui, v, speed, range);
    ui.end_row();
}

fn number(ui: &mut egui::Ui, v: &mut f64, speed: f64, range: [f64; 2]) -> egui::Response {
    ui.add(
        egui::DragValue::new(v)
            .speed(speed)
            .range(range[0]..=range[1])
            .max_decimals(5),
    )
}

/// The gravities there are to choose from.
const DOWN: [(&str, [f64; 3]); 5] = [
    ("Down (−Z)", [0.0, 0.0, -9.81]),
    ("Along −Y", [0.0, -9.81, 0.0]),
    ("Along +Y", [0.0, 9.81, 0.0]),
    ("Along −X", [-9.81, 0.0, 0.0]),
    ("None", [0.0; 3]),
];

impl NurbixApp {
    /// The window opened; a project without a study gets an empty one.
    pub(super) fn open_moving(&mut self) {
        self.moving.open = true;
        if self.settings.motion.is_none() {
            self.settings.motion = Some(Study::default());
        }
    }

    fn mates_now(&self) -> Vec<(u64, f64, Vec<Mate>)> {
        let b = self.bodies.iter();
        b.map(|b| (b.id, b.density, b.mates.clone())).collect()
    }

    /// The motion worked out, if it still is that of the project as it stands.
    fn moving_now(&self) -> Option<&Shown> {
        let s = self.moving.shown.as_ref()?;
        let ids: Vec<u64> = self.bodies.iter().map(|b| b.id).collect();
        let same = self.settings.motion.as_ref() == Some(&s.study)
            && self.state_of(&ids) == s.bodies
            && self.mates_now() == s.mates;
        same.then_some(s)
    }

    /// The motion worked out, for the film.
    pub(super) fn motion_ready(&self) -> Option<Arc<Outcome>> {
        self.moving_now().map(|s| s.outcome.clone())
    }

    pub(super) fn moving_work(&mut self) {
        self.stop_mate_motion();
        self.close_motion_study();
        self.when_built(|app: &mut Self| app.moving_work_built());
    }

    fn moving_work_built(&mut self) {
        let Some(mut study) = self.settings.motion.clone() else {
            return;
        };
        study.tidy(&self.bodies);
        refresh_cache(&self.bodies, &mut self.cache);
        let vars = crate::family::values(&self.settings, self.settings.active).unwrap_or_default();
        let (bodies, cache) = self.model_copy();
        let ids: Vec<u64> = self.bodies.iter().map(|b| b.id).collect();
        self.run_task(tr("Motion simulation").into(), &ids, move || {
            let t = std::time::Instant::now();
            let made = mechanism::work(&study, &bodies, &cache, &vars, &|_| {});
            let secs = t.elapsed().as_secs_f64();
            Box::new(move |app: &mut Self| app.moving_take(study, made, secs))
        });
    }

    fn moving_take(&mut self, study: Study, made: Result<Outcome, String>, secs: f64) {
        self.settings.motion = Some(study.clone());
        let was = self.moving.shown.is_some();
        match made {
            Ok(o) => {
                self.status = match &o.stopped {
                    None => tf!(
                        "Motion simulation: {} s of motion, in {:.1} s",
                        figure(o.seconds()),
                        secs
                    ),
                    Some((t, why)) => tf!(
                        "Motion simulation: stopped after {} s: {}",
                        figure(*t),
                        tr_said(why)
                    ),
                };
                let ids: Vec<u64> = self.bodies.iter().map(|b| b.id).collect();
                // the curves looked at stay, where there still is such a thing
                self.moving
                    .curves
                    .retain(|(t, c)| channel(&o.told, t, c).is_some());
                if self.moving.curves.is_empty() {
                    let first = study
                        .joints
                        .iter()
                        .find(|j| !matches!(j.motor, Motor::Free));
                    let name = first.and_then(|j| {
                        let b = self.bodies.iter().find(|b| b.id == j.body)?;
                        (j.mate < b.mates.len())
                            .then(|| mechanism::joint_name(&self.bodies, b, j.mate))
                    });
                    let of = o.told.iter().find(|t| Some(&t.title) == name.as_ref());
                    if let Some(t) = of.or(o.told.first()) {
                        let has = |n: &str| t.channels.iter().find(|c| c.name == n);
                        let list = ["speed", "motor torque", "motor force", "force"];
                        let some = list.iter().filter_map(|n| has(n)).take(2);
                        self.moving.curves = some.map(|c| (t.title.clone(), c.name)).collect();
                    }
                }
                self.moving.shown = Some(Shown {
                    study,
                    bodies: self.state_of(&ids),
                    mates: self.mates_now(),
                    outcome: Arc::new(o),
                });
                (self.moving.at, self.moving.playing) = (0.0, !self.work.inline);
            }
            Err(e) => {
                self.moving.shown = None;
                self.status = tf!("Motion simulation: {}", tr_said(&e));
            }
        }
        self.upload_pending |= was || self.moving.shown.is_some();
    }

    fn moving_do(&mut self, what: Do) {
        match what {
            Do::Work => self.moving_work(),
            Do::Close => {
                (self.moving.open, self.moving.playing) = (false, false);
                self.upload_pending = true;
            }
            Do::AddForce(torque) => {
                let Some((body, at, dir)) = self.picked_spot() else {
                    self.status = tr("Pick a face first (Select faces)").into();
                    return;
                };
                let Some(study) = &mut self.settings.motion else {
                    return;
                };
                study.forces.push(Force {
                    body,
                    at,
                    dir: dir.map(|v| -v + 0.0),
                    torque,
                    turns: false,
                    size: if torque { "1" } else { "10" }.into(),
                });
                self.moving.part = Some(Part::Force(study.forces.len() - 1));
            }
            Do::AddSpring => {
                let picked = self.picked_bodies();
                let spot = |id: u64| {
                    let built = self.cache.get(id)?;
                    let c = built
                        .centroid
                        .unwrap_or((built.bounds.0 + built.bounds.1) * 0.5);
                    Some((id, [c.x, c.y, c.z]))
                };
                // (a picked face says where on its body; the other end is that body's middle)
                let face = self.picked_spot().map(|(id, at, _)| (id, at));
                let ends: Vec<_> = (picked.iter())
                    .filter_map(|&id| face.filter(|f| f.0 == id).or_else(|| spot(id)))
                    .collect();
                let [a, b] = ends[..] else {
                    self.status = tr("Select the two bodies the spring is between").into();
                    return;
                };
                let Some(study) = &mut self.settings.motion else {
                    return;
                };
                study.springs.push(Link {
                    bodies: [a.0, b.0],
                    at: [a.1, b.1],
                    stiffness: 1.0,
                    damping: 0.0,
                    length: 0.0,
                });
                self.moving.part = Some(Part::Spring(study.springs.len() - 1));
            }
            Do::Drop(part) => {
                let Some(study) = &mut self.settings.motion else {
                    return;
                };
                match part {
                    Part::Force(k) if k < study.forces.len() => drop(study.forces.remove(k)),
                    Part::Spring(k) if k < study.springs.len() => drop(study.springs.remove(k)),
                    _ => {}
                }
                self.moving.part = None;
            }
        }
        self.dirty = true;
    }

    /// The picked face's middle and the way it looks (for a round one its axis), in its body's
    /// own frame.
    fn picked_spot(&self) -> Option<(u64, [f64; 3], [f64; 3])> {
        let (id, f) = self.selected_face?;
        let built = self.cache.get(id)?;
        let of = built.mesh.triangles.iter().zip(&built.tri_face);
        let (mut at, mut normal, mut area) = (Vec3::ZERO, Vec3::ZERO, 0.0);
        let mut corner = Vec3::ZERO;
        for (t, _) in of.filter(|(_, g)| **g as usize == f) {
            let [a, b, c] = t.map(|k| built.mesh.vertices[k as usize]);
            let n = (b - a).cross(c - a) * 0.5;
            let l = n.length();
            at += (a + b + c) * (l / 3.0);
            normal += n;
            area += l;
            corner = n;
        }
        if area <= 0.0 {
            return None;
        }
        // (a face that looks every way: what stays level all round it)
        let n = if normal.length() > 0.05 * area {
            normal
        } else {
            let axis = built
                .part
                .as_ref()
                .and_then(|p| match &p.faces.get(f)?.surface {
                    nurbix_brep::Surface::Cylinder { frame, .. }
                    | nurbix_brep::Surface::Cone { frame, .. } => Some(frame.z),
                    _ => None,
                });
            axis.unwrap_or(corner)
        };
        let clean = |v: Vec3| [v.x, v.y, v.z].map(|x| (x * 1e9).round() / 1e9 + 0.0);
        Some((id, clean(at / area), clean(n / n.length().max(1e-300))))
    }

    fn moving_save(&mut self) {
        let Some(o) = self.moving_now().map(|s| s.outcome.clone()) else {
            return;
        };
        let file = rfd::FileDialog::new()
            .add_filter("CSV", &["csv"])
            .set_file_name("motion.csv");
        let Some(path) = file.save_file() else { return };
        self.status = match std::fs::write(&path, o.csv()) {
            Ok(()) => tf!("Saved {}", path.display()),
            Err(e) => tf!("Not saved: {}", e),
        };
    }

    /// The player moved on.
    pub(super) fn moving_tick(&mut self, ctx: &egui::Context) {
        if !self.moving.open || !self.moving.playing {
            return;
        }
        let Some(end) = self.moving_now().map(|s| s.outcome.seconds()) else {
            self.moving.playing = false;
            self.upload_pending = true;
            return;
        };
        let dt = ctx.input(|i| i.stable_dt).min(0.1) as f64;
        self.moving.at += dt * self.moving.speed;
        if self.moving.at >= end {
            (self.moving.at, self.moving.playing) = match self.moving.again && end > 0.0 {
                true => (self.moving.at % end, true),
                false => (end, false),
            };
        }
        self.upload_pending = true;
        ctx.request_repaint();
    }

    /// The bodies where the motion has them at the moment shown.
    pub(super) fn moving_pose(&self, bodies: &mut [Body]) {
        if let Some(s) = self.moving_now() {
            s.outcome.pose(bodies, self.moving.at);
        }
    }

    pub(super) fn moving_shown(&self) -> bool {
        self.moving.open && self.moving.shown.is_some() && self.moving_now().is_some()
    }

    /// The forces in the joints and the loads at the moment shown, as arrows.
    pub(super) fn draw_forces(&self, ui: &egui::Ui, rect: egui::Rect) {
        if !self.moving.open || !self.moving.arrows {
            return;
        }
        let Some(s) = self.moving_now() else { return };
        let painter = ui.painter_at(rect);
        let most = s.outcome.most_force();
        if most <= 0.0 {
            return;
        }
        let size = self.camera.pixel_size(rect.height() as f64) * 90.0;
        let on = |p: Vec3| {
            let q = (self.camera).project(p, rect.width() as f64, rect.height() as f64)?;
            Some(egui::pos2(
                rect.left() + q[0] as f32,
                rect.top() + q[1] as f32,
            ))
        };
        for a in s.outcome.arrows(self.moving.at) {
            let f = a.force.length();
            if f < 1e-3 * most {
                continue;
            }
            // (what is small is still seen)
            let long = size * (0.15 + 0.85 * f / most);
            let (Some(p), Some(q)) = (on(a.at), on(a.at + a.force * (long / f))) else {
                continue;
            };
            let col = match a.load {
                true => Color32::from_rgb(120, 200, 255),
                false => Color32::from_rgb(255, 170, 60),
            };
            let (p, q) = if a.load { (p - (q - p), p) } else { (p, q) };
            painter.arrow(p, q - p, egui::Stroke::new(2.0, col));
            let text = tf!("{} N", figure_short(f));
            let font = egui::FontId::proportional(11.0);
            let text = painter.layout_no_wrap(text, font, Color32::WHITE);
            let at = q + egui::vec2(6.0, -6.0 - text.size().y);
            let ground = egui::Rect::from_min_size(at, text.size()).expand2(egui::vec2(3.0, 1.0));
            painter.rect_filled(ground, 3.0, Color32::from_black_alpha(150));
            painter.galley(at, text, Color32::WHITE);
        }
    }

    pub(super) fn moving_ui(&mut self, ctx: &egui::Context) {
        if !self.moving.open {
            return;
        }
        let Some(mut study) = self.settings.motion.clone() else {
            // (the project was changed for another one)
            self.moving.open = false;
            return;
        };
        let before = study.clone();
        let outcome = self.moving_now().map(|s| s.outcome.clone());
        let stale = outcome.is_none() && self.moving.shown.is_some();
        let bodies = &self.bodies;
        let state = &mut self.moving;
        let mut ask: Vec<Do> = Vec::new();
        crate::ui::task_window(tr("Motion simulation")).show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                if ui
                    .button(tr("Work out"))
                    .on_hover_text(tr(
                        "The motion from where the bodies stand, with the forces in every joint",
                    ))
                    .clicked()
                {
                    ask.push(Do::Work);
                }
                if ui.button(tr("Close")).clicked() {
                    ask.push(Do::Close);
                }
            });
            if stale {
                ui.weak(tr("Changed since it was worked out."));
            }
            if let Some(o) = &outcome {
                outcome_ui(ui, o);
            }
            ui.add_space(4.0);
            time_ui(ui, &mut study);
            joints_ui(ui, &mut study, bodies, state);
            loads_ui(ui, &mut study, bodies, state, &mut ask);
            match state.part {
                Some(Part::Joint(b, m)) => joint_ui(ui, &mut study, bodies, (b, m)),
                Some(Part::Force(k)) => force_ui(ui, &mut study, k, &mut ask),
                Some(Part::Spring(k)) => spring_ui(ui, &mut study, k, &mut ask),
                None => {}
            }
        });
        if study != before {
            self.settings.motion = Some(study);
            self.dirty = true;
            self.upload_pending = true;
        }
        for a in ask {
            self.moving_do(a);
        }
    }

    /// For screenshots: a motor on a pair of gears and a rack, or on a crank with its piston.
    pub(super) fn moving_demo(&mut self) {
        self.work.inline = true;
        self.open_moving();
        let first = self.bodies.iter().find(|b| {
            (b.mates.first()).is_some_and(|m| m.kind == MateKind::Revolute && m.follow.is_none())
        });
        let Some(lead) = first.map(|b| b.id) else {
            return;
        };
        for b in self.bodies.iter_mut() {
            b.density = 7.85e-3;
            b.mates.iter_mut().for_each(|m| m.limits = None);
        }
        let Some(study) = &mut self.settings.motion else {
            return;
        };
        study.of_mut(lead, 0).motor = Motor::Speed {
            speed: 120.0,
            within: 0.5,
        };
        study.seconds = 1.5;
        let follower = (self.bodies.iter())
            .find(|b| b.mates.first().is_some_and(|m| m.follow.is_some()))
            .map(|b| b.id);
        if let Some(id) = follower {
            study.of_mut(id, 0).brake = 2.0;
        }
        self.moving_work();
        self.moving.at = 0.9;
        self.moving.part = Some(Part::Joint(lead, 0));
        self.upload_pending = true;
    }
}

fn figure_short(v: f64) -> String {
    match v.abs() {
        a if a >= 100.0 => format!("{v:.0}"),
        a if a >= 1.0 => format!("{v:.1}"),
        _ => format!("{v:.3}"),
    }
}

fn time_ui(ui: &mut egui::Ui, study: &mut Study) {
    if !crate::ui::section(ui, tr("Time and gravity")) {
        return;
    }
    egui::Grid::new("motion_time").num_columns(2).show(ui, |ui| {
        value(ui, tr("For (s)"), &mut study.seconds, 0.05, [0.001, 86_400.0]);
        ui.label(tr("Moments a second"))
            .on_hover_text(tr("How finely the motion is kept and drawn; it is worked out as finely as it has to be"));
        number(ui, &mut study.rate, 1.0, [1.0, 100_000.0]);
        ui.end_row();
        ui.label(tr("Gravity"));
        let own = DOWN.iter().find(|d| d.1 == study.gravity);
        egui::ComboBox::from_id_salt("motion_gravity")
            .selected_text(tr(own.map_or("Other", |d| d.0)))
            .show_ui(ui, |ui| {
                for (name, g) in DOWN {
                    ui.selectable_value(&mut study.gravity, g, tr(name));
                }
            });
        ui.end_row();
        ui.label(tr("X, Y, Z (m/s²)"));
        ui.horizontal(|ui| {
            for v in &mut study.gravity {
                number(ui, v, 0.05, [-1000.0, 1000.0]);
            }
        });
        ui.end_row();
    });
}

/// What a joint is given, in a few words.
fn said(u: &Use, way: Way, coupled: bool) -> Option<String> {
    let turn = way == Way::Turn;
    let (speed, push) = if turn {
        ("1/min", "N·m")
    } else {
        ("mm/s", "N")
    };
    let mut out = Vec::new();
    match &u.motor {
        Motor::Free => {}
        Motor::Held => out.push(tr("held").to_string()),
        Motor::Speed { speed: v, .. } => out.push(format!("{} {speed}", figure(*v))),
        Motor::Through { points } => out.push(tf!("through {} places", points.len())),
        Motor::SpeedBy { formula } | Motor::PlaceBy { formula } => out.push(formula.clone()),
        Motor::Effort { formula } => out.push(format!("{formula} {push}")),
    }
    if u.brake > 0.0 {
        out.push(tf!("brake {}", format!("{} {push}", figure(u.brake))));
    }
    if u.friction > 0.0 {
        out.push(tf!("friction {}", figure(u.friction)));
    }
    if u.damping > 0.0 {
        out.push(tr("damped").into());
    }
    if u.spring > 0.0 {
        out.push(tr("spring").into());
    }
    if coupled {
        out.insert(0, tr("coupled").into());
    }
    (!out.is_empty()).then(|| out.join(", "))
}

fn joints_ui(ui: &mut egui::Ui, study: &mut Study, bodies: &[Body], state: &mut MotionState) {
    if !crate::ui::section(ui, tr("Joints")) {
        return;
    }
    let mut any = false;
    for b in bodies {
        for (k, m) in b.mates.iter().enumerate() {
            let Some(way) = mechanism::way_of(b, k) else {
                continue;
            };
            any = true;
            let name = mechanism::joint_name(bodies, b, k);
            let used = study.of(b.id, k).cloned().unwrap_or_default();
            let on = state.part == Some(Part::Joint(b.id, k));
            let mut text = RichText::new(&name);
            if !matches!(used.motor, Motor::Free) {
                text = text.strong();
            }
            let said = said(&used, way, m.follow.is_some());
            let r = ui.add(egui::Button::selectable(on, text).truncate());
            if r.on_hover_text(format!("{name}\n{}", said.as_deref().unwrap_or(tr("free"))))
                .clicked()
            {
                state.part = (!on).then_some(Part::Joint(b.id, k));
            }
            if let Some(said) = said {
                ui.indent(("motion_said", b.id, k), |ui| ui.weak(said));
            }
        }
    }
    if !any {
        ui.weak(tr("Nothing can move yet: mate the bodies with hinges and sliders first (Assembly ▸ Mate)."));
    } else {
        ui.weak(tr("Bodies do not touch one another here: mates, couplings and the limits of mates hold them."));
    }
}

fn joint_ui(ui: &mut egui::Ui, study: &mut Study, bodies: &[Body], (body, mate): (u64, usize)) {
    let Some(b) = bodies.iter().find(|b| b.id == body) else {
        return;
    };
    let (Some(way), Some(m)) = (mechanism::way_of(b, mate), b.mates.get(mate)) else {
        return;
    };
    ui.separator();
    ui.add(egui::Label::new(RichText::new(mechanism::joint_name(bodies, b, mate)).strong()).wrap());
    let turn = way == Way::Turn;
    let mut u = study.of(body, mate).cloned().unwrap_or(Use {
        body,
        mate,
        ..Use::default()
    });
    let had = u.clone();
    let many = [0.0, 1e9];
    let either = |a: &'static str, b: &'static str| tr(if turn { a } else { b });
    egui::Grid::new("motion_joint").num_columns(2).show(ui, |ui| {
        if m.follow.is_none() {
            ui.label(tr("Driven by"));
            egui::ComboBox::from_id_salt("motion_motor")
                .selected_text(tr(u.motor.label()))
                .width(118.0)
                .truncate()
                .show_ui(ui, |ui| {
                    for k in Motor::all() {
                        let on = k.label() == u.motor.label();
                        if ui.selectable_label(on, tr(k.label())).clicked() && !on {
                            u.motor = k;
                        }
                    }
                });
            ui.end_row();
            motor_ui(ui, &mut u.motor, turn);
        }
        ui.label(either("Brake (N·m)", "Brake (N)"))
            .on_hover_text(tr("Always against the motion, however fast it is: a load, a brake, the friction of seals"));
        number(ui, &mut u.brake, 0.1, many);
        ui.end_row();
        ui.label(tr("Friction coefficient"))
            .on_hover_text(tr("By the load on the joint: about 0.0015 for ball bearings, 0.1 for a greased bush"));
        number(ui, &mut u.friction, 0.005, [0.0, 10.0]);
        ui.end_row();
        if turn && u.friction > 0.0 {
            value(ui, tr("at the diameter (mm)"), &mut u.across, 0.5, [0.0, 1e5]);
        }
        ui.label(either("Damping (N·m for 1/min)", "Damping (N for mm/s)"));
        number(ui, &mut u.damping, 0.001, many);
        ui.end_row();
        ui.label(either("Spring (N·m for 1°)", "Spring (N for 1 mm)"));
        number(ui, &mut u.spring, 0.01, many);
        ui.end_row();
        if u.spring > 0.0 {
            value(ui, either("slack at (°)", "slack at (mm)"), &mut u.slack, 0.5, [-1e6, 1e6]);
        }
        if m.limits.is_some() {
            ui.label(tr("Bounce at its limits"))
                .on_hover_text(tr("How much of its speed comes back: 0 it stays there, 1 all of it"));
            number(ui, &mut u.bounce, 0.01, [0.0, 1.0]);
            ui.end_row();
        }
        if let Some(f) = &m.follow {
            if matches!(f.kind, Coupling::Gear | Coupling::RackPinion) {
                let mut angle = u.pressure.unwrap_or(20.0);
                value(ui, tr("Pressure angle (°)"), &mut angle, 0.1, [0.0, 45.0]);
                u.pressure = (angle != 20.0).then_some(angle);
                ui.label(tr("Helix angle (°)"))
                    .on_hover_text(tr("Above 0 where the leading gear's teeth are right-handed: the shafts are pushed along as well"));
                number(ui, &mut u.helix, 0.1, [-60.0, 60.0]);
                ui.end_row();
            }
            if f.kind == Coupling::Belt {
                ui.label(tr("Put on with (N)"))
                    .on_hover_text(tr("The pull in each side of the belt at rest; 0 for a chain"));
                number(ui, &mut u.tension, 1.0, many);
                ui.end_row();
            }
        }
    });
    if u != had {
        *study.of_mut(body, mate) = u;
    }
}

fn motor_ui(ui: &mut egui::Ui, motor: &mut Motor, turn: bool) {
    let either = |a: &'static str, b: &'static str| tr(if turn { a } else { b });
    let text = |ui: &mut egui::Ui, label: &str, f: &mut String| {
        ui.label(label).on_hover_text(tr("With t, the seconds gone by, and the project's parameters; sin and cos take degrees. A torque or a force may use x, the joint's value, and v, its speed, too."));
        ui.add(egui::TextEdit::singleline(f).desired_width(140.0));
        ui.end_row();
    };
    match motor {
        Motor::Free | Motor::Held => {}
        Motor::Speed { speed, within } => {
            value(
                ui,
                either("Speed (1/min)", "Speed (mm/s)"),
                speed,
                1.0,
                [-1e7, 1e7],
            );
            value(ui, tr("run up within (s)"), within, 0.01, [0.0, 1e5]);
        }
        Motor::Through { points } => {
            let mut drop = None;
            for (k, p) in points.iter_mut().enumerate() {
                ui.label(if k == 0 { either("s, °", "s, mm") } else { "" });
                ui.horizontal(|ui| {
                    number(ui, &mut p[0], 0.01, [0.0, 1e5]);
                    number(ui, &mut p[1], 0.5, [-1e7, 1e7]);
                    if k > 1 && ui.small_button("×").clicked() {
                        drop = Some(k);
                    }
                });
                ui.end_row();
            }
            if let Some(k) = drop {
                points.remove(k);
            }
            ui.label("");
            if ui
                .small_button(tr("+ Place"))
                .on_hover_text(tr(
                    "It goes smoothly through them, at rest at the first and the last",
                ))
                .clicked()
            {
                let last = points.last().copied().unwrap_or([0.0; 2]);
                points.push([last[0] + 1.0, last[1]]);
            }
            ui.end_row();
        }
        Motor::SpeedBy { formula } => text(ui, either("1/min =", "mm/s ="), formula),
        Motor::PlaceBy { formula } => text(ui, either("° =", "mm ="), formula),
        Motor::Effort { formula } => text(ui, either("N·m =", "N ="), formula),
    }
}

fn loads_ui(
    ui: &mut egui::Ui,
    study: &mut Study,
    bodies: &[Body],
    state: &mut MotionState,
    ask: &mut Vec<Do>,
) {
    if !crate::ui::section(ui, tr("Loads and springs")) {
        return;
    }
    let name = |id: u64| {
        let b = bodies.iter().find(|b| b.id == id);
        b.map_or("?".to_string(), |b| b.name.clone())
    };
    let mut row = |ui: &mut egui::Ui, part: Part, text: String| {
        let on = state.part == Some(part);
        if ui
            .add(egui::Button::selectable(on, text).truncate())
            .clicked()
        {
            state.part = (!on).then_some(part);
        }
    };
    for (k, f) in study.forces.iter().enumerate() {
        let unit = if f.torque { "N·m" } else { "N" };
        let kind = tr(if f.torque { "Torque" } else { "Force" });
        row(
            ui,
            Part::Force(k),
            format!("{kind} {} {unit}: {}", f.size, name(f.body)),
        );
    }
    for (k, s) in study.springs.iter().enumerate() {
        let [a, b] = s.bodies.map(name);
        row(ui, Part::Spring(k), format!("{} {a} – {b}", tr("Spring")));
    }
    ui.horizontal_wrapped(|ui| {
        if ui
            .button(tr("+ Force"))
            .on_hover_text(tr("On the picked face, into it"))
            .clicked()
        {
            ask.push(Do::AddForce(false));
        }
        if ui
            .button(tr("+ Torque"))
            .on_hover_text(tr(
                "About the picked face's direction, or a round face's axis",
            ))
            .clicked()
        {
            ask.push(Do::AddForce(true));
        }
        if ui
            .button(tr("+ Spring"))
            .on_hover_text(tr(
                "Between the two selected bodies: from the picked face, or from their middles",
            ))
            .clicked()
        {
            ask.push(Do::AddSpring);
        }
    });
}

fn force_ui(ui: &mut egui::Ui, study: &mut Study, k: usize, ask: &mut Vec<Do>) {
    let Some(f) = study.forces.get_mut(k) else {
        return;
    };
    ui.separator();
    egui::Grid::new("motion_force")
        .num_columns(2)
        .show(ui, |ui| {
            ui.label(tr(if f.torque {
                "Torque (N·m)"
            } else {
                "Force (N)"
            }))
            .on_hover_text(tr("A number, or a formula of t, the seconds gone by"));
            ui.add(egui::TextEdit::singleline(&mut f.size).desired_width(140.0));
            ui.end_row();
            let three = |ui: &mut egui::Ui, label: &str, v: &mut [f64; 3], speed: f64| {
                ui.label(label);
                ui.horizontal(|ui| {
                    v.iter_mut()
                        .for_each(|v| drop(number(ui, v, speed, [-1e6, 1e6])))
                });
                ui.end_row();
            };
            three(ui, tr("Direction"), &mut f.dir, 0.01);
            if !f.torque {
                three(ui, tr("At (mm, on the body)"), &mut f.at, 0.1);
            }
        });
    ui.checkbox(&mut f.turns, tr("Its direction turns with the body"));
    if ui.button(tr("Remove")).clicked() {
        ask.push(Do::Drop(Part::Force(k)));
    }
}

fn spring_ui(ui: &mut egui::Ui, study: &mut Study, k: usize, ask: &mut Vec<Do>) {
    let Some(s) = study.springs.get_mut(k) else {
        return;
    };
    ui.separator();
    egui::Grid::new("motion_spring")
        .num_columns(2)
        .show(ui, |ui| {
            value(
                ui,
                tr("Spring (N for 1 mm)"),
                &mut s.stiffness,
                0.1,
                [0.0, 1e9],
            );
            value(
                ui,
                tr("Damping (N for mm/s)"),
                &mut s.damping,
                0.001,
                [0.0, 1e9],
            );
            ui.label(tr("Length without a load (mm)"))
                .on_hover_text(tr("0: as long as it is at the start"));
            number(ui, &mut s.length, 0.5, [0.0, 1e6]);
            ui.end_row();
        });
    if ui.button(tr("Remove")).clicked() {
        ask.push(Do::Drop(Part::Spring(k)));
    }
}

/// What is to be known about what came out; the curves are below the view.
fn outcome_ui(ui: &mut egui::Ui, o: &Outcome) {
    let pal = crate::ui::palette(ui.ctx());
    if let Some((t, why)) = &o.stopped {
        let text = tf!("It stops after {} s: {}", figure(*t), tr_said(why));
        ui.add(egui::Label::new(RichText::new(text).color(pal.danger)).wrap());
    }
    for n in &o.notes {
        ui.add(egui::Label::new(RichText::new(n).color(pal.warn).small()).wrap());
    }
}

impl NurbixApp {
    /// The motion worked out, below the view: the player and the curves over time.
    pub(super) fn moving_strip(&mut self, ui: &mut egui::Ui) {
        if !self.moving_shown() {
            return;
        }
        let Some(o) = self.moving_now().map(|s| s.outcome.clone()) else {
            return;
        };
        let was = (self.moving.at, self.moving.arrows);
        let high = (ui.available_height() * 0.6).max(120.0);
        let mut save = false;
        egui::Panel::bottom("motion_strip")
            .resizable(true)
            .default_size(230.0)
            .size_range(110.0..=high)
            .show(ui, |ui| {
                ui.set_min_height(ui.available_height());
                ui.add_space(4.0);
                save = player_ui(ui, &o, &mut self.moving);
                curves_ui(ui, &o, &mut self.moving);
            });
        self.upload_pending |= was != (self.moving.at, self.moving.arrows);
        if save {
            self.moving_save();
        }
    }
}

/// The player's row; whether the table is to be saved.
fn player_ui(ui: &mut egui::Ui, o: &Outcome, state: &mut MotionState) -> bool {
    let end = o.seconds();
    let mut save = false;
    ui.horizontal(|ui| {
        let r = crate::ui::play_button(ui, false, state.playing);
        if r.on_hover_text(tr("Play or stop")).clicked() {
            if !state.playing && state.at >= end {
                state.at = 0.0;
            }
            state.playing = !state.playing;
        }
        ui.monospace(format!("{:.3} / {} s", state.at, figure(end)));
        // (the rest from the right, and the slider what is left between)
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let r = ui.button(tr("Save as CSV…"));
            save = r
                .on_hover_text(tr("Everything over time as a table"))
                .clicked();
            if ui
                .add_enabled(state.curves.len() < 6, egui::Button::new(tr("+ Curve")))
                .clicked()
            {
                let next = state.curves.last().cloned();
                let first = o
                    .told
                    .first()
                    .map(|t| (t.title.clone(), t.channels[0].name));
                state.curves.extend(next.or(first));
            }
            ui.checkbox(&mut state.arrows, tr("Forces"))
                .on_hover_text(tr("The force each joint puts on its body, and the loads"));
            ui.checkbox(&mut state.again, tr("Over and over"));
            egui::ComboBox::from_id_salt("motion_speed")
                .selected_text(pace(state.speed))
                .width(64.0)
                .show_ui(ui, |ui| {
                    for v in [0.01, 0.05, 0.1, 0.25, 0.5, 1.0, 2.0, 5.0] {
                        ui.selectable_value(&mut state.speed, v, pace(v));
                    }
                });
            ui.spacing_mut().slider_width = (ui.available_width() - 12.0).max(60.0);
            let slider = egui::Slider::new(&mut state.at, 0.0..=end.max(1e-9)).show_value(false);
            if ui.add(slider).dragged() {
                state.playing = false;
            }
        });
    });
    save
}

/// How fast it is played beside the real thing.
fn pace(v: f64) -> String {
    match v < 1.0 {
        true => format!("1:{:.0}", 1.0 / v),
        false => format!("{v:.0}×"),
    }
}

/// The curves side by side, each with its own measure.
fn curves_ui(ui: &mut egui::Ui, o: &Outcome, state: &mut MotionState) {
    let pal = crate::ui::palette(ui.ctx());
    let count = state.curves.len();
    if count == 0 {
        ui.weak(tr(
            "Add a curve to see a speed, a force or a power over time.",
        ));
        return;
    }
    let (mut drop, mut pointed) = (None, None);
    let size = ui.available_size();
    let gap = 14.0;
    let wide = ((size.x - gap * (count - 1) as f32) / count as f32).max(80.0);
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = gap;
        for (k, (title, name)) in state.curves.iter_mut().enumerate() {
            ui.allocate_ui_with_layout(
                egui::vec2(wide, size.y),
                egui::Layout::top_down(egui::Align::Min),
                |ui| {
                    ui.set_width(wide);
                    ui.spacing_mut().item_spacing = egui::vec2(6.0, 3.0);
                    drop = drop.or(picks_ui(ui, k, o, title, name).then_some(k));
                    let Some(c) = channel(&o.told, title, name) else {
                        return;
                    };
                    let at = state.pointed.unwrap_or(state.at);
                    let now = c.values.get(o.at(at)).copied().unwrap_or(0.0);
                    let (j, most) = c.most();
                    ui.horizontal(|ui| {
                        ui.strong(format!("{} {}", figure(now), c.unit));
                        let far = tf!(
                            "at most {} {} at {} s",
                            figure(most),
                            c.unit,
                            figure(o.times[j])
                        );
                        ui.add(egui::Label::new(RichText::new(far).small().weak()).truncate());
                    });
                    let high = (ui.available_height() - 4.0).max(40.0);
                    let r = curve(
                        ui,
                        high,
                        (&o.times, &c.values),
                        (state.at, state.pointed),
                        &pal,
                    );
                    pointed = pointed.or(r.0);
                    if let Some(t) = r.1 {
                        (state.at, state.playing) = (t, false);
                    }
                },
            );
        }
    });
    if pointed != state.pointed {
        state.pointed = pointed;
        ui.ctx().request_repaint();
    }
    if let Some(k) = drop {
        state.curves.remove(k);
    }
}

/// What curve `k` is of; whether it is to go.
fn picks_ui(
    ui: &mut egui::Ui,
    k: usize,
    o: &Outcome,
    title: &mut String,
    name: &mut &'static str,
) -> bool {
    let mut gone = false;
    ui.horizontal(|ui| {
        let wide = (ui.available_width() - 40.0).max(60.0);
        egui::ComboBox::from_id_salt(("motion_of", k))
            .selected_text(title.as_str())
            .width(wide * 0.58)
            .truncate()
            .show_ui(ui, |ui| {
                for t in &o.told {
                    if ui.selectable_label(*title == t.title, &t.title).clicked() {
                        *title = t.title.clone();
                        if !t.channels.iter().any(|c| c.name == *name) {
                            *name = t.channels[0].name;
                        }
                    }
                }
            });
        egui::ComboBox::from_id_salt(("motion_what", k))
            .selected_text(tr(name))
            .width(wide * 0.42)
            .truncate()
            .show_ui(ui, |ui| {
                let of = o.told.iter().find(|t| t.title == *title);
                for c in of.iter().flat_map(|t| &t.channels) {
                    ui.selectable_value(name, c.name, format!("{} ({})", tr(c.name), c.unit));
                }
            });
        gone = ui.small_button("×").clicked();
    });
    gone
}

/// A round step that goes into `span` about `times` times.
fn step(span: f64, times: f64) -> f64 {
    let raw = span / times;
    let ten = 10f64.powf(raw.log10().floor());
    let k = [1.0, 2.0, 5.0, 10.0].into_iter().find(|k| k * ten >= raw);
    k.unwrap_or(10.0) * ten
}

/// Values over times as a curve with a mark at the moment shown and one at the moment pointed
/// at; the moment under the pointer, and the one that was clicked.
fn curve(
    ui: &mut egui::Ui,
    high: f32,
    (times, values): (&[f64], &[f64]),
    (now, pointed): (f64, Option<f64>),
    pal: &crate::ui::theme::Palette,
) -> (Option<f64>, Option<f64>) {
    let size = egui::vec2(ui.available_width(), high);
    let (rect, resp) = ui.allocate_exact_size(size, egui::Sense::click_and_drag());
    let Some(end) = times.last().copied().filter(|t| *t > 0.0) else {
        return (None, None);
    };
    let (mut lo, mut hi) = (0.0f64, 0.0f64);
    for v in values {
        (lo, hi) = (lo.min(*v), hi.max(*v));
    }
    if hi - lo < 1e-9 {
        hi = lo + 1.0;
    }
    let room = 0.08 * (hi - lo);
    let (lo, hi) = (lo - if lo < 0.0 { room } else { 0.0 }, hi + room);
    let area = egui::Rect::from_min_max(
        rect.min + egui::vec2(46.0, 4.0),
        rect.max - egui::vec2(8.0, 15.0),
    );
    let x = |t: f64| area.left() + area.width() * (t / end) as f32;
    let y = |v: f64| area.bottom() - area.height() * ((v - lo) / (hi - lo)) as f32;
    let painter = ui.painter_at(rect);
    let font = egui::FontId::proportional(10.0);
    let faint = egui::Stroke::new(1.0, pal.border);
    let d = step(hi - lo, (area.height() as f64 / 34.0).clamp(1.5, 6.0));
    let mut v = (lo / d).ceil() * d;
    while v <= hi {
        let zero = v.abs() < 1e-9 * d;
        let line = if zero {
            egui::Stroke::new(1.0, pal.text_faint)
        } else {
            faint
        };
        painter.hline(area.x_range(), y(v), line);
        let at = egui::pos2(area.left() - 5.0, y(v));
        let text = figure(if zero { 0.0 } else { v });
        painter.text(
            at,
            egui::Align2::RIGHT_CENTER,
            text,
            font.clone(),
            pal.text_dim,
        );
        v += d;
    }
    let d = step(end, (area.width() as f64 / 70.0).clamp(2.0, 10.0));
    let mut t = 0.0;
    while t <= end * (1.0 + 1e-9) {
        let at = egui::pos2(x(t), area.bottom() + 3.0);
        let align = match t {
            0.0 => egui::Align2::LEFT_TOP,
            t if x(t) > area.right() - 12.0 => egui::Align2::RIGHT_TOP,
            _ => egui::Align2::CENTER_TOP,
        };
        painter.text(at, align, figure(t), font.clone(), pal.text_dim);
        t += d;
    }
    // (no more than the least and the most in each column of the picture)
    let wide = (2.0 * area.width()).max(2.0) as usize;
    let part = values.len().div_ceil(wide).max(1);
    let mut line = Vec::new();
    for (ts, vs) in times.chunks(part).zip(values.chunks(part)) {
        let end = |s: f64| (0..vs.len()).max_by(|a, b| (s * vs[*a]).total_cmp(&(s * vs[*b])));
        let mut two = [end(-1.0).unwrap_or(0), end(1.0).unwrap_or(0)];
        two.sort_unstable();
        line.extend(two.map(|k| egui::pos2(x(ts[k]), y(vs[k]))));
    }
    line.dedup();
    painter.add(egui::Shape::line(line, egui::Stroke::new(2.0, pal.accent)));
    let mark = |t: f64, line: Color32| {
        let k = times.partition_point(|s| *s < t).min(times.len() - 1);
        painter.vline(
            x(t.clamp(0.0, end)),
            area.y_range(),
            egui::Stroke::new(1.0, line),
        );
        let at = egui::pos2(x(times[k]), y(values[k]));
        painter.circle(at, 4.0, pal.accent, egui::Stroke::new(2.0, pal.panel));
    };
    mark(now, pal.text_dim);
    if let Some(t) = pointed {
        mark(t, pal.text_faint);
    }
    let over = |p: egui::Pos2| end * ((p.x - area.left()) / area.width()).clamp(0.0, 1.0) as f64;
    let hit = resp
        .interact_pointer_pos()
        .filter(|_| resp.clicked() || resp.dragged());
    (resp.hover_pos().map(over), hit.map(over))
}

fn channel<'a>(told: &'a [Told], title: &str, name: &str) -> Option<&'a mechanism::Channel> {
    let t = told.iter().find(|t| t.title == title)?;
    t.channels.iter().find(|c| c.name == name)
}
