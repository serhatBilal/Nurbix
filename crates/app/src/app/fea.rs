//! Analysis ▸ Strength study: the window of the project's studies (see [`crate::strength`]),
//! and their outcome on the body: its elements in colours, bent as they bend.

use super::NurbixApp;
use crate::gpu::{LineVertex, Vertex};
use crate::i18n::{tf, tr, tr_said};
use crate::job::FacePick;
use crate::job_show::Solid;
use crate::model::Body;
use crate::strength::bolts::{Class, Screw};
use crate::strength::{
    self, axis_of, short, thin, v3, Act, As, Join, Kind, Measure, On, Outcome, Spin, Study, Stuff,
    Warm, Wear, What,
};
use eframe::egui::{self, Color32, Pos2, Rect, RichText, Stroke};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::sync::Arc;

pub struct FeaState {
    pub open: bool,
    /// The study worked on, and the condition picked in it.
    pub at: usize,
    pub act: Option<usize>,
    pub shown: Option<Shown>,
    pub measure: Measure,
    /// The mode shown, or whether the body is shown unloaded again.
    pub shape: usize,
    /// How much larger than it is the movement is drawn: a share of what fits.
    pub bend: f64,
    pub on: bool,
    pub lines: bool,
    pub swing: bool,
    /// The bodies the study is not of, shown beside its outcome.
    pub others: bool,
    /// Which joint of a frame the next condition is put on.
    pub joint: usize,
    drawn: Drawn,
    pub rest: Vec<Study>,
}

impl Default for FeaState {
    fn default() -> FeaState {
        FeaState {
            open: false,
            at: 0,
            act: None,
            shown: None,
            measure: Measure::Stress,
            shape: 0,
            bend: 1.0,
            on: true,
            lines: true,
            swing: true,
            others: false,
            joint: 0,
            drawn: Drawn::default(),
            rest: Vec::new(),
        }
    }
}

/// An outcome, and what it is of.
pub struct Shown {
    pub study: Study,
    bodies: Vec<(u64, u64)>,
    pub outcome: Arc<Outcome>,
}

#[derive(Default)]
struct Drawn {
    solid: Solid,
    lines: Vec<LineVertex>,
    /// The corners as drawn, skin after skin.
    at: Vec<Vec<Vec3>>,
}

enum Do {
    Work,
    New,
    Copy,
    Drop,
    Add(What),
    Bolt,
    /// The shape found as a body of its own.
    Take,
    Remove(usize),
    Spin,
    Export(bool),
    Redraw,
}

/// Blue – cyan – green – yellow – red for `t` in 0..1.
fn colour(t: f64) -> [f32; 3] {
    let t = if t.is_finite() {
        t.clamp(0.0, 1.0) as f32
    } else {
        0.0
    };
    let stops: [[f32; 3]; 5] = [
        [0.15, 0.25, 0.9],
        [0.1, 0.75, 0.9],
        [0.2, 0.8, 0.25],
        [0.95, 0.85, 0.15],
        [0.9, 0.15, 0.1],
    ];
    let x = t * 4.0;
    let i = (x.floor() as usize).min(3);
    let f = x - i as f32;
    std::array::from_fn(|k| stops[i][k] + (stops[i + 1][k] - stops[i][k]) * f)
}

/// The ends of a measure's scale, and where a value is on it (red: what to look at).
struct Scale {
    low: f64,
    high: f64,
    measure: Measure,
}

impl Scale {
    fn of(o: &Outcome, m: Measure) -> Option<Scale> {
        let [lo, hi] = o.range(m)?;
        let (low, high) = match m {
            Measure::Stress | Measure::Moved | Measure::Yielded | Measure::Left => (0.0, hi.0),
            // (what is safe ten times over is all one)
            Measure::Safety => (lo.0, hi.0.min(10f64.max(2.0 * lo.0))),
            _ => (lo.0, hi.0),
        };
        Some(Scale {
            low,
            high: if high > low {
                high
            } else {
                low + 1e-9_f64.max(1e-9 * low.abs())
            },
            measure: m,
        })
    }

    fn at(&self, v: f64) -> f64 {
        match self.measure {
            Measure::Life => 1.0 - (v / self.low).ln() / (self.high / self.low).ln(),
            Measure::Safety => 1.0 - (v - self.low) / (self.high - self.low),
            _ => (v - self.low) / (self.high - self.low),
        }
    }

    /// The value at `t` of the scale's height.
    fn value(&self, t: f64) -> f64 {
        match self.measure {
            Measure::Life => self.low * (self.high / self.low).powf(1.0 - t),
            Measure::Safety => self.low + (self.high - self.low) * (1.0 - t),
            _ => self.low + (self.high - self.low) * t,
        }
    }
}

/// Whether an outcome is one of movement that goes on.
fn moving(o: &Outcome) -> bool {
    !o.modes.is_empty() || matches!(o.kind, Kind::Harmonic | Kind::Transient)
}

/// The measures an outcome has, the first the one to begin with.
fn measures(o: &Outcome) -> Vec<Measure> {
    let mut out: Vec<Measure> = match o.kind {
        Kind::Modes | Kind::Buckling => vec![Measure::Shape],
        _ => Vec::new(),
    };
    let heat = Measure::Warmth;
    let own = o.skins.first().map_or(&[][..], |s| &s.fields[..]);
    out.extend(own.iter().map(|f| f.0).filter(|m| *m != heat));
    out.extend(own.iter().map(|f| f.0).filter(|m| *m == heat));
    if let Some(k) = out.iter().position(|m| *m == Measure::Stress) {
        out.remove(k);
        out.insert(0, Measure::Stress);
    }
    out
}

impl NurbixApp {
    /// The window opened; a project without a study gets one of the selected body.
    pub(super) fn fea_open(&mut self) {
        if self.settings.strength.is_empty() {
            let Some(id) = self.selected else {
                self.status = tr("Select a solid body first").into();
                return;
            };
            self.fea_new(id);
        }
        self.fea.open = true;
        self.upload_pending = true;
    }

    fn fea_new(&mut self, body: u64) {
        let n = self.settings.strength.len() + 1;
        let mut study = Study::new(format!("{} {n}", tr("Study")), body);
        // (what it can only be taken as)
        let b = self.bodies.iter().find(|b| b.id == body);
        if b.is_some_and(|b| strength::beams::members(b).is_ok()) {
            study.model = As::Beams;
        } else if self.part_of(body).is_some_and(|p| p.is_sheet()) {
            (study.model, study.thick) = (As::Thin, 1.0);
        }
        self.settings.strength.push(study);
        (self.fea.at, self.fea.act) = (n - 1, None);
        self.dirty = true;
    }

    fn fea_study(&self) -> Option<&Study> {
        self.settings.strength.get(self.fea.at)
    }

    /// The outcome, if it still is that of the study and the bodies as they are.
    fn fea_now(&self) -> Option<&Shown> {
        let s = self.fea.shown.as_ref()?;
        let ids: Vec<u64> = s.bodies.iter().map(|b| b.0).collect();
        // (its name and how it is looked at change nothing)
        let same = |a: &Study| {
            let mut a = a.clone();
            a.name.clone_from(&s.study.name);
            a == s.study
        };
        (self.fea_study().is_some_and(same) && self.state_of(&ids) == s.bodies).then_some(s)
    }

    pub(super) fn fea_work(&mut self) {
        self.when_built(|app: &mut Self| {
            let Some(study) = app.fea_study().cloned() else {
                return;
            };
            crate::model::refresh_cache(&app.bodies, &mut app.cache);
            let (bodies, cache) = app.model_copy();
            let ids: Vec<u64> = match study.join {
                Join::Alone => vec![study.body],
                _ => app.bodies.iter().map(|b| b.id).collect(),
            };
            let reads = ids.clone();
            app.run_task_told(tr("Strength study").into(), &ids, move |far| {
                let t = std::time::Instant::now();
                let made = strength::work(&study, &bodies, &cache, &|t| far.told(t));
                let secs = t.elapsed().as_secs_f64();
                Box::new(move |app: &mut Self| app.fea_take(study, &reads, made, secs))
            });
        });
    }

    fn fea_take(&mut self, study: Study, ids: &[u64], made: Result<Outcome, String>, secs: f64) {
        self.upload_pending = true;
        match made {
            Err(e) => {
                self.fea.shown = None;
                self.status = tf!("Strength study: {}", tr_said(&e));
            }
            Ok(o) => {
                self.status = tf!("{} worked out in {:.1} s", study.name, secs);
                let has = measures(&o);
                if !has.contains(&self.fea.measure) {
                    self.fea.measure = has.first().copied().unwrap_or(Measure::Stress);
                }
                self.fea.shape = o.worst;
                self.fea.on = true;
                self.fea.shown = Some(Shown {
                    study,
                    bodies: self.state_of(ids),
                    outcome: Arc::new(o),
                });
                self.fea_draw(None);
            }
        }
    }

    fn fea_showing(&self) -> Option<&Shown> {
        (self.fea.open && self.fea.on)
            .then(|| self.fea_now())
            .flatten()
    }

    /// The bodies whose place the outcome takes in the view.
    pub(super) fn fea_bodies(&self) -> Vec<u64> {
        let own = self
            .fea_showing()
            .map(|s| s.outcome.skins.iter().map(|k| k.body).collect());
        own.unwrap_or_default()
    }

    /// The bodies left in view beside an outcome shown alone, none when nothing is left out.
    pub(super) fn fea_alone(&self) -> Option<Vec<u64>> {
        let own = self.fea_bodies();
        (!self.fea.others && !own.is_empty()).then_some(own)
    }

    pub(super) fn fea_drawn(&self) -> Option<(&Solid, &[LineVertex])> {
        self.fea_showing()?;
        Some((&self.fea.drawn.solid, &self.fea.drawn.lines))
    }

    /// How many times larger than it is the movement is drawn.
    fn fea_scale(&self, o: &Outcome) -> f64 {
        let far = match o.range(Measure::Moved) {
            Some([_, most]) => most.0,
            None => o.farthest(0),
        };
        let all = o.skins.iter().flat_map(|s| &s.at);
        let (lo, hi) = all.fold(([f64::MAX; 3], [f64::MIN; 3]), |(lo, hi), p| {
            let p = [p.x, p.y, p.z];
            (
                std::array::from_fn(|k| lo[k].min(p[k])),
                std::array::from_fn(|k| hi[k].max(p[k])),
            )
        });
        let size = (v3(hi) - v3(lo)).length();
        match (o.kind, far > 0.0) {
            (_, false) => 0.0,
            (Kind::Static | Kind::Shape | Kind::Harmonic | Kind::Transient, _) => {
                // a round figure
                let v = 0.08 * size / far;
                let by = 10f64.powf(v.log10().floor());
                let round = [5.0, 2.0, 1.0]
                    .into_iter()
                    .find(|r| v >= r * by)
                    .unwrap_or(1.0)
                    * by;
                self.fea.bend * round.max(1.0)
            }
            _ => self.fea.bend * 0.08 * size,
        }
    }

    /// The triangles as they are looked at: at rest, or so much of a round of their movement on.
    fn fea_draw(&mut self, clock: Option<f64>) {
        let Some(o) = self.fea.shown.as_ref().map(|s| s.outcome.clone()) else {
            return;
        };
        let (swing, other) = clock.map_or((0.0, 1.0), |c| {
            let a = c * std::f64::consts::TAU;
            match o.kind {
                Kind::Harmonic => (a.sin(), a.cos()),
                _ => (0.0, a.sin()),
            }
        });
        let by = self.fea_scale(&o)
            * if o.kind == Kind::Transient {
                1.0
            } else {
                other
            };
        let aside = self.fea_scale(&o) * swing;
        let modes = matches!(o.kind, Kind::Modes | Kind::Buckling);
        let far = o.farthest(self.fea.shape).max(1e-300);
        let scale = Scale::of(&o, self.fea.measure);
        let mut out = Drawn::default();
        for s in &o.skins {
            let shown = match (o.kind, clock) {
                (Kind::Harmonic, _) => 0,
                (Kind::Transient, Some(c)) => (c * s.moves.len() as f64) as usize,
                _ => self.fea.shape,
            };
            let moves = s.moves.get(shown);
            // (a swing's other half)
            let half = s.moves.get(1).filter(|_| o.kind == Kind::Harmonic);
            let at: Vec<Vec3> = match (moves, half) {
                (Some(m), Some(h)) => (s.at.iter().zip(m).zip(h))
                    .map(|((p, m), h)| *p + *m * by - *h * aside)
                    .collect(),
                (Some(m), None) => s.at.iter().zip(m).map(|(p, m)| *p + *m * by).collect(),
                _ => s.at.clone(),
            };
            let values = s
                .fields
                .iter()
                .find(|f| f.0 == self.fea.measure)
                .map(|f| &f.1);
            let col = |n: usize| match (modes, moves, values, &scale) {
                (true, Some(m), ..) => colour(m[n].length() / far),
                (_, _, Some(v), Some(s)) => colour(s.at(v[n])),
                _ => [0.7; 3],
            };
            // a corner is lit as one with the triangles about it that lie nearly as its own does, so
            // that what is round looks round and sharp edges stay sharp
            let ways: Vec<Vec3> = (s.tris.iter())
                .map(|t| {
                    let [a, b, c] = t.map(|n| at[n as usize]);
                    (b - a).cross(c - a)
                })
                .collect();
            let mut about: Vec<Vec<u32>> = vec![Vec::new(); at.len()];
            for (k, t) in s.tris.iter().enumerate() {
                t.iter().for_each(|n| about[*n as usize].push(k as u32));
            }
            let mut made: HashMap<(u32, [i32; 3]), u32> = HashMap::new();
            let f = |v: Vec3| [v.x as f32, v.y as f32, v.z as f32];
            for (t, way) in s.tris.iter().zip(&ways) {
                let long = way.length();
                for n in t {
                    let near = about[*n as usize].iter().map(|k| ways[*k as usize]);
                    let sum = near
                        .filter(|w| w.dot(*way) > 0.82 * w.length() * long)
                        .fold(Vec3::ZERO, |a, w| a + w);
                    let normal = f(sum / sum.length().max(1e-300));
                    let next = out.solid.tris.len() as u32;
                    let id = *made
                        .entry((*n, normal.map(|v| (v * 200.0).round() as i32)))
                        .or_insert(next);
                    if id == next {
                        out.solid.tris.push(Vertex {
                            pos: f(at[*n as usize]),
                            normal,
                            color: col(*n as usize),
                        });
                    }
                    out.solid.indices.push(id);
                }
            }
            if self.fea.lines {
                for n in s.lines.iter().flatten() {
                    let c = col(*n as usize).map(|c| c * 0.62);
                    out.lines.push(LineVertex {
                        pos: f(at[*n as usize]),
                        color: c,
                    });
                }
            }
            out.at.push(at);
        }
        self.fea.drawn = out;
        self.upload_pending = true;
    }

    fn fea_do(&mut self, what: Do) {
        match what {
            Do::Work => self.fea_work(),
            Do::Redraw => self.fea_draw(None),
            Do::New => {
                let own = self.fea_study().map(|s| s.body);
                match self.selected.or(own) {
                    Some(id) => self.fea_new(id),
                    None => self.status = tr("Select a solid body first").into(),
                }
            }
            Do::Copy => {
                let Some(mut s) = self.fea_study().cloned() else {
                    return;
                };
                s.name = tf!("{} (copy)", s.name);
                self.settings.strength.push(s);
                self.fea.at = self.settings.strength.len() - 1;
            }
            Do::Drop => {
                if self.fea.at < self.settings.strength.len() {
                    self.settings.strength.remove(self.fea.at);
                }
                (self.fea.at, self.fea.act) = (self.fea.at.saturating_sub(1), None);
                if self.settings.strength.is_empty() {
                    self.fea.open = false;
                }
            }
            Do::Add(w) => self.fea_add(w),
            Do::Take => self.fea_take_shape(),
            Do::Bolt => {
                let wide = self.selected_face.and_then(|(b, f)| {
                    let part = self.part_of(b)?;
                    match &part.faces.get(f)?.surface {
                        nurbix_brep::Surface::Cylinder { radius, .. } => Some(2.0 * radius),
                        _ => None,
                    }
                });
                let Some(d) = wide else {
                    self.status =
                        tr("Pick the wall of the hole under the bolt's head first (Select faces)")
                            .into();
                    return;
                };
                let at = self.fea.at;
                if let Some(s) = self.settings.strength.get_mut(at) {
                    let first = !s.acts.iter().any(|a| matches!(a.what, What::Bolt(_)));
                    s.join = Join::Touching;
                    if first && s.friction == 0.0 {
                        s.friction = 0.15;
                    }
                }
                self.fea_add(What::Bolt(Screw::for_hole(d)));
            }
            Do::Remove(k) => {
                let at = self.fea.at;
                if let Some(s) = self.settings.strength.get_mut(at) {
                    if k < s.acts.len() {
                        s.acts.remove(k);
                    }
                }
                self.fea.act = None;
            }
            Do::Spin => {
                let Some((id, f)) = self.selected_face else {
                    self.status = tr("Pick a face first (Select faces)").into();
                    return;
                };
                let axis = self.part_of(id).and_then(|p| axis_of(&p, f));
                let at = self.fea.at;
                match (axis, self.settings.strength.get_mut(at)) {
                    (Some((o, z)), Some(s)) if s.body == id => {
                        let speed = s.spin.map_or(1500.0, |s| s.speed);
                        let (at, dir) = ([o.x, o.y, o.z], [z.x, z.y, z.z]);
                        s.spin = Some(Spin { at, dir, speed });
                    }
                    _ => {
                        self.status =
                            tr("Pick a round face of the body studied: it turns about its axis")
                                .into()
                    }
                }
            }
            Do::Export(inp) => self.fea_export(inp),
        }
        self.dirty = true;
        self.upload_pending = true;
    }

    /// `what` put on the picked face, on the picked edge of a surface, or on a frame's joint.
    fn fea_add(&mut self, what: What) {
        let Some(study) = self.fea_study() else {
            return;
        };
        let (id, thin, beams) = (
            study.body,
            study.model == As::Thin,
            study.model == As::Beams,
        );
        let own = |on: u64| on == id || study.join != Join::Alone;
        let on = if let Some((b, f)) = self.selected_face.filter(|f| own(f.0)) {
            self.part_of(b)
                .and_then(|p| FacePick::of(b, &p, f))
                .map(On::Face)
        } else if let (true, Some((b, e))) = (thin, self.selected_edge.filter(|e| e.0 == id)) {
            let part = self.part_of(b);
            part.and_then(|p| p.edges().get(e).map(|e| thin::middle_of(e)))
                .map(|m| On::Edge([m.x, m.y, m.z]))
        } else if beams {
            let b = self.bodies.iter().find(|b| b.id == id);
            b.and_then(|b| {
                let m = strength::beams::members(b).ok()?;
                let p = b
                    .world_xform()
                    .inverse()
                    .point(*m.joints.get(self.fea.joint)?);
                Some(On::Joint([p.x, p.y, p.z]))
            })
        } else {
            None
        };
        let Some(on) = on else {
            self.status = tr("Pick a face of the body studied first (Select faces)").into();
            return;
        };
        let at = self.fea.at;
        if let Some(s) = self.settings.strength.get_mut(at) {
            s.acts.push(Act { on, what });
            self.fea.act = Some(s.acts.len() - 1);
        }
    }

    fn fea_export(&mut self, inp: bool) {
        let Some(o) = self.fea_now().map(|s| s.outcome.clone()) else {
            return;
        };
        let (filter, ext, name) = if inp {
            ("CalculiX input", "inp", "analysis.inp")
        } else {
            ("VTK", "vtk", "analysis.vtk")
        };
        let file = rfd::FileDialog::new()
            .add_filter(filter, &[ext])
            .set_file_name(name);
        let Some(path) = file.save_file() else { return };
        self.status = match o.write(&path) {
            Ok(()) => tf!("Written {}", path.display()),
            Err(e) => tf!("Export failed: {}", tr_said(&e)),
        };
    }

    pub(super) fn fea_ui(&mut self, ctx: &egui::Context) {
        if !self.fea.open {
            return;
        }
        let at = self
            .fea
            .at
            .min(self.settings.strength.len().saturating_sub(1));
        self.fea.at = at;
        let Some(mut study) = self.settings.strength.get(at).cloned() else {
            // (the project was changed for another one)
            self.fea.open = false;
            return;
        };
        if self.fea.act.is_some_and(|k| k >= study.acts.len()) {
            self.fea.act = None;
        }
        let before = study.clone();
        let names: Vec<String> = self
            .settings
            .strength
            .iter()
            .map(|s| s.name.clone())
            .collect();
        let outcome = self.fea_now().map(|s| s.outcome.clone());
        let stale = outcome.is_none() && self.fea.shown.is_some();
        let bodies = &self.bodies;
        let joints = match study.model {
            As::Beams => bodies
                .iter()
                .find(|b| b.id == study.body)
                .and_then(|b| strength::beams::members(b).ok()),
            _ => None,
        };
        let joints = joints.map_or(0, |m| m.meets);
        let state = &mut self.fea;
        let mut ask: Vec<Do> = Vec::new();
        let mut open = true;
        crate::ui::task_window(tr("Strength study")).open(&mut open).show(ctx, |ui| {
            top_ui(ui, &mut study, state, &names, &mut ask);
            if stale {
                ui.weak(tr("Changed since it was worked out."));
            }
            if let Some(o) = &outcome {
                outcome_ui(ui, &study, o, state, bodies, &mut ask);
            }
            what_ui(ui, &mut study, bodies);
            stuff_ui(ui, &mut study);
            acts_ui(ui, &mut study, bodies, state, joints, &mut ask);
            shaking::shaken_ui(ui, &mut study);
            shaping::shape_ui(ui, &mut study);
            whole_ui(ui, &mut study, &mut ask);
            ui.add_space(6.0);
            ui.label(
                RichText::new(tr("An estimate for design, not a certified analysis: check important parts by other means (hand calculation, a test, an accredited tool)."))
                    .small()
                    .weak(),
            );
        });
        if study != before {
            let at = self.fea.at.min(self.settings.strength.len() - 1);
            self.settings.strength[at] = study;
            self.dirty = true;
            self.upload_pending = true;
        }
        if !open {
            self.fea.open = false;
            self.upload_pending = true;
        }
        for a in ask {
            self.fea_do(a);
        }
        self.fea_swing(ctx);
    }

    /// Modes swing while they are looked at.
    fn fea_swing(&mut self, ctx: &egui::Context) {
        let Some(s) = self.fea_showing() else { return };
        if !self.fea.swing || self.work.inline || !moving(&s.outcome) {
            return;
        }
        let round = if s.outcome.kind == Kind::Transient {
            6.0
        } else {
            1.6
        };
        let t = ctx.input(|i| i.time);
        self.fea_draw(Some((t / round).fract()));
        ctx.request_repaint_after(std::time::Duration::from_millis(33));
    }

    /// Over the view: what is held and loaded, the scale of the colours, and the value under
    /// the pointer.
    pub(super) fn fea_overlay(&self, ui: &egui::Ui, rect: Rect) {
        if !self.fea.open {
            return;
        }
        let on = |p: Vec3| {
            let q = (self.camera).project(p, rect.width() as f64, rect.height() as f64)?;
            Some(Pos2::new(
                rect.left() + q[0] as f32,
                rect.top() + q[1] as f32,
            ))
        };
        let painter = ui.painter_at(rect);
        let shown = self.fea_showing();
        if let Some(s) = shown {
            self.fea_legend(ui, rect, &s.outcome);
            self.fea_marks(&painter, &on, s);
            self.fea_probe(ui, rect, s);
        }
        if shown.is_none_or(|s| s.outcome.kind.still()) {
            self.fea_acts(&painter, rect, &on, shown.is_none());
        }
    }

    fn fea_acts(
        &self,
        painter: &egui::Painter,
        rect: Rect,
        on: &dyn Fn(Vec3) -> Option<Pos2>,
        bare: bool,
    ) {
        let Some(study) = self.fea_study() else {
            return;
        };
        let size = self.camera.pixel_size(rect.height() as f64);
        let font = egui::FontId::proportional(11.0);
        let label = |at: Pos2, text: String| {
            let text = painter.layout_no_wrap(text, font.clone(), Color32::WHITE);
            let ground = Rect::from_min_size(at, text.size()).expand2(egui::vec2(3.0, 1.0));
            painter.rect_filled(ground, 3.0, Color32::from_black_alpha(150));
            painter.galley(at, text, Color32::WHITE);
        };
        if study.model == As::Beams && bare {
            let b = self.bodies.iter().find(|b| b.id == study.body);
            if let Some(m) = b.and_then(|b| strength::beams::members(b).ok()) {
                for (k, p) in m.joints.iter().enumerate().take(m.meets) {
                    let Some(p) = on(*p) else { continue };
                    let col = match k == self.fea.joint {
                        true => Color32::from_rgb(255, 170, 60),
                        false => Color32::from_rgb(150, 170, 190),
                    };
                    painter.circle(p, 4.0, col, Stroke::new(1.0, Color32::BLACK));
                    label(p + egui::vec2(7.0, 4.0), format!("{}", k + 1));
                }
            }
        }
        for (k, a) in study.acts.iter().enumerate() {
            let Some((at, out)) = self.fea_spot(study, a) else {
                continue;
            };
            let Some(p) = on(at) else { continue };
            let picked = self.fea.act == Some(k);
            let hold = Color32::from_rgb(110, 200, 120);
            let load = Color32::from_rgb(255, 170, 60);
            let heat = Color32::from_rgb(240, 110, 110);
            let col = match a.what {
                w if w.holds() => hold,
                w if w.is_heat() => heat,
                _ => load,
            };
            let way = match a.what {
                What::Force(f) | What::Bearing(f) => v3(f),
                What::Pressure(p) => out * -p,
                What::Torque(t) => out * t,
                _ => Vec3::ZERO,
            };
            if way.length() > 0.0 {
                let to = way * (70.0 * size / way.length());
                // (a pull stands on the face, a push comes to it)
                let pull = way.dot(out) > 0.0;
                let (from, to) = if pull { (at, at + to) } else { (at - to, at) };
                if let (Some(p), Some(q)) = (on(from), on(to)) {
                    painter.arrow(p, q - p, Stroke::new(if picked { 3.5 } else { 2.0 }, col));
                    let free = if pull { q } else { p };
                    label(free + egui::vec2(6.0, -6.0), said(&a.what));
                }
            } else {
                let s = if picked { 7.0 } else { 5.0 };
                painter.rect(
                    Rect::from_center_size(p, egui::vec2(2.0 * s, 2.0 * s)),
                    2.0,
                    col,
                    Stroke::new(1.0, Color32::BLACK),
                    egui::StrokeKind::Outside,
                );
                if picked || a.what.is_heat() {
                    label(p + egui::vec2(10.0, -6.0), said(&a.what));
                }
            }
        }
    }

    /// Where a condition is in the world, and the way out of the body there (for a round face
    /// its axis).
    fn fea_spot(&self, study: &Study, a: &Act) -> Option<(Vec3, Vec3)> {
        let of = |id: u64| {
            self.bodies
                .iter()
                .find(|b| b.id == id)
                .map(|b| b.world_xform())
        };
        match a.on {
            On::Joint(p) | On::Edge(p) => Some((of(study.body)?.point(v3(p)), Vec3::ZERO)),
            On::Face(f) => {
                let part = self.part_of(f.body)?;
                let xf = of(f.body)?;
                let k = f.resolve(&part)?;
                let (at, out) = axis_of(&part, k).unwrap_or((v3(f.at), Vec3::ZERO));
                let round = !matches!(part.faces[k].surface, nurbix_brep::Surface::Plane(_));
                // (at the height of the face, on its axis)
                let at = if round {
                    at + out * (v3(f.at) - at).dot(out)
                } else {
                    v3(f.at)
                };
                Some((xf.point(at), xf.dir(out)))
            }
        }
    }

    /// Where the most and the least are.
    fn fea_marks(&self, painter: &egui::Painter, on: &dyn Fn(Vec3) -> Option<Pos2>, s: &Shown) {
        let m = self.fea.measure;
        let Some([lo, hi]) = s.outcome.range(m) else {
            return;
        };
        let worst = match m {
            Measure::Shape => return,
            Measure::Safety | Measure::Life | Measure::Push => lo,
            _ => hi,
        };
        let at = self.fea.drawn.at.get(worst.1).and_then(|a| a.get(worst.2));
        let Some(p) = at.and_then(|p| on(*p)) else {
            return;
        };
        painter.circle(p, 4.0, Color32::WHITE, Stroke::new(1.5, Color32::BLACK));
        let text = value_said(m, worst.0);
        let font = egui::FontId::proportional(12.0);
        let text = painter.layout_no_wrap(text, font, Color32::WHITE);
        let at = p + egui::vec2(9.0, -18.0);
        let ground = Rect::from_min_size(at, text.size()).expand2(egui::vec2(4.0, 2.0));
        painter.rect_filled(ground, 3.0, Color32::from_black_alpha(170));
        painter.galley(at, text, Color32::WHITE);
    }

    /// The value where the pointer is.
    fn fea_probe(&self, ui: &egui::Ui, rect: Rect, s: &Shown) {
        let Some(p) = ui.ctx().pointer_hover_pos().filter(|p| rect.contains(*p)) else {
            return;
        };
        if ui.ctx().input(|i| i.pointer.any_down())
            || ui.ctx().is_pointer_over_egui() && self.work.inline
        {
            return;
        }
        let aspect = rect.width() as f64 / rect.height().max(1.0) as f64;
        let x = 2.0 * (p.x - rect.left()) as f64 / rect.width() as f64 - 1.0;
        let y = 1.0 - 2.0 * (p.y - rect.top()) as f64 / rect.height() as f64;
        let (o, d) = self.camera.ray(x, y, aspect);
        let mut best: Option<(f64, f64)> = None;
        for (skin, at) in s.outcome.skins.iter().zip(&self.fea.drawn.at) {
            let Some(v) = skin.fields.iter().find(|f| f.0 == self.fea.measure) else {
                continue;
            };
            for t in &skin.tris {
                let [a, b, c] = t.map(|n| at[n as usize]);
                if let Some((far, [u, w])) = hit(o, d, [a, b, c]) {
                    if best.is_none_or(|b| far < b.0) {
                        let [x, y, z] = t.map(|n| v.1[n as usize]);
                        best = Some((far, x * (1.0 - u - w) + y * u + z * w));
                    }
                }
            }
        }
        let Some((_, v)) = best else { return };
        let painter = ui.painter_at(rect);
        let font = egui::FontId::proportional(12.0);
        let text = painter.layout_no_wrap(value_said(self.fea.measure, v), font, Color32::WHITE);
        let at = p + egui::vec2(16.0, 14.0);
        let ground = Rect::from_min_size(at, text.size()).expand2(egui::vec2(5.0, 3.0));
        painter.rect_filled(ground, 3.0, Color32::from_black_alpha(190));
        painter.galley(at, text, Color32::WHITE);
    }

    /// The colours' scale at the left of the view.
    fn fea_legend(&self, ui: &egui::Ui, rect: Rect, o: &Outcome) {
        let modes = matches!(o.kind, Kind::Modes | Kind::Buckling);
        let m = self.fea.measure;
        let (title, ticks): (String, Vec<String>) = if modes {
            let Some((f, _)) = o.modes.get(self.fea.shape) else {
                return;
            };
            let title = match o.kind {
                Kind::Buckling => tf!(
                    "mode {}: at {} times the loads",
                    self.fea.shape + 1,
                    short(*f)
                ),
                _ => tf!("mode {}: {} Hz", self.fea.shape + 1, short(*f)),
            };
            (
                title,
                vec![
                    "1".into(),
                    String::new(),
                    "0.5".into(),
                    String::new(),
                    "0".into(),
                ],
            )
        } else {
            let Some(s) = Scale::of(o, m) else { return };
            let title = match m.unit() {
                "" => tr(m.label()).to_string(),
                u => format!("{} ({u})", tr(m.label())),
            };
            (
                title,
                (0..5)
                    .map(|k| short(s.value(1.0 - k as f64 / 4.0)))
                    .collect(),
            )
        };
        let times = self.fea_scale(o);
        let bent = o.kind.still() || matches!(o.kind, Kind::Harmonic | Kind::Transient);
        let under = (bent && times > 0.0).then(|| tf!("drawn bent {} times", short(times)));
        // at the left, clear of the view cube, on a card so it reads over any model
        let pal = crate::ui::palette(ui.ctx());
        let painter = ui.painter_at(rect);
        let font = egui::FontId::proportional(12.0);
        let heading = painter.layout_no_wrap(title, font.clone(), pal.text);
        let under = under
            .map(|t| painter.layout_no_wrap(t, egui::FontId::proportional(10.5), pal.text_dim));
        let tall = (rect.height() - 180.0).clamp(80.0, 200.0);
        let at = rect.left_top() + egui::vec2(16.0, 16.0);
        let wide = under
            .as_ref()
            .map_or(0.0, |u| u.size().x)
            .max(heading.size().x)
            .max(90.0);
        let foot = if under.is_some() { 18.0 } else { 0.0 };
        let card = Rect::from_min_size(at, egui::vec2(wide + 20.0, tall + 46.0 + foot));
        painter.rect(
            card,
            8.0,
            pal.panel.gamma_multiply(0.92),
            Stroke::new(1.0, pal.border),
            egui::StrokeKind::Inside,
        );
        painter.galley(at + egui::vec2(10.0, 8.0), heading, pal.text);
        let (x, y0, w) = (at.x + 10.0, at.y + 32.0, 14.0);
        let n = 40;
        for i in 0..n {
            let t = i as f32 / n as f32;
            let [r, g, b] = colour(1.0 - t as f64).map(|c| (c * 255.0) as u8);
            let size = egui::vec2(w, tall / n as f32 + 1.0);
            painter.rect_filled(
                Rect::from_min_size(Pos2::new(x, y0 + t * tall), size),
                0.0,
                Color32::from_rgb(r, g, b),
            );
        }
        for (k, text) in ticks.into_iter().enumerate() {
            let y = y0 + k as f32 / 4.0 * tall;
            painter.line_segment(
                [Pos2::new(x + w, y), Pos2::new(x + w + 4.0, y)],
                Stroke::new(1.0, pal.text_dim),
            );
            painter.text(
                Pos2::new(x + w + 8.0, y),
                egui::Align2::LEFT_CENTER,
                text,
                font.clone(),
                pal.text,
            );
        }
        if let Some(u) = under {
            painter.galley(Pos2::new(x, y0 + tall + 12.0), u, pal.text_dim);
        }
    }
}

/// Where a ray meets a triangle: how far, and the shares of its second and third corner.
fn hit(o: Vec3, d: Vec3, [a, b, c]: [Vec3; 3]) -> Option<(f64, [f64; 2])> {
    let (e, f) = (b - a, c - a);
    let p = d.cross(f);
    let det = e.dot(p);
    if det == 0.0 {
        return None;
    }
    let s = o - a;
    let u = s.dot(p) / det;
    let q = s.cross(e);
    let v = d.dot(q) / det;
    let t = f.dot(q) / det;
    (u >= 0.0 && v >= 0.0 && u + v <= 1.0 && t > 0.0).then_some((t, [u, v]))
}

fn value_said(m: Measure, v: f64) -> String {
    match m {
        Measure::Life => tf!("{} times", short(v)),
        _ if m.unit().is_empty() => short(v),
        _ => format!("{} {}", short(v), m.unit()),
    }
}

/// A condition in a few words.
fn said(w: &What) -> String {
    let len = |f: &[f64; 3]| short(v3(*f).length());
    match w {
        What::Fixed => tr("Fixed").into(),
        What::Slides { .. } => tr("Sliding").into(),
        What::Held(k) => {
            let on: Vec<&str> = ["X", "Y", "Z"]
                .into_iter()
                .zip(k)
                .filter(|k| *k.1)
                .map(|k| k.0)
                .collect();
            tf!("Held along {}", on.join(" "))
        }
        What::Force(f) => format!("{} {} N", tr("Force"), len(f)),
        What::Pressure(p) => format!("{} {} MPa", tr("Pressure"), short(*p)),
        What::Torque(t) => format!("{} {} N·m", tr("Torque"), short(*t)),
        What::Bearing(f) => format!("{} {} N", tr("Bearing load"), len(f)),
        What::Temperature(t) => format!("{} °C", short(*t)),
        What::Heat(q) => tf!("{} W in", short(*q)),
        What::Convection(h, t) => format!(
            "{} {} W/(m²·K), {} °C",
            tr("Convection"),
            short(*h),
            short(*t)
        ),
        What::Bolt(b) => format!("{} M{} {}", tr("Bolt"), short(b.size), b.class.label()),
        What::Kept => tr("Stays as it is").into(),
    }
}

fn number(ui: &mut egui::Ui, v: &mut f64, speed: f64, range: [f64; 2]) -> egui::Response {
    ui.add(
        egui::DragValue::new(v)
            .speed(speed)
            .range(range[0]..=range[1])
            .max_decimals(6),
    )
}

fn choice<T: PartialEq + Copy>(
    ui: &mut egui::Ui,
    id: &str,
    v: &mut T,
    all: &[T],
    name: &dyn Fn(T) -> &'static str,
) {
    crate::ui::list(ui, id, 168.0)
        .selected_text(tr(name(*v)))
        .show_ui(ui, |ui| {
            for a in all {
                ui.selectable_value(v, *a, tr(name(*a)));
            }
        });
}

fn top_ui(
    ui: &mut egui::Ui,
    study: &mut Study,
    state: &mut FeaState,
    names: &[String],
    ask: &mut Vec<Do>,
) {
    ui.horizontal(|ui| {
        let text = names.get(state.at).cloned().unwrap_or_default();
        let was = state.at;
        egui::ComboBox::from_id_salt("study")
            .selected_text(text)
            .width(120.0)
            .show_ui(ui, |ui| {
                for (k, n) in names.iter().enumerate() {
                    ui.selectable_value(&mut state.at, k, n);
                }
            });
        if state.at != was {
            state.act = None;
        }
        if ui
            .button("+")
            .on_hover_text(tr("Another study, of the selected body"))
            .clicked()
        {
            ask.push(Do::New);
        }
        if ui
            .button(tr("Copy"))
            .on_hover_text(tr("Another study like this one"))
            .clicked()
        {
            ask.push(Do::Copy);
        }
        if ui.button(tr("Delete")).clicked() {
            ask.push(Do::Drop);
        }
    });
    ui.add(egui::TextEdit::singleline(&mut study.name).desired_width(f32::INFINITY));
    let col = crate::ui::palette(ui.ctx()).accent;
    let button =
        egui::Button::new(RichText::new(tr("Work out")).strong().color(Color32::WHITE)).fill(col);
    if ui.add_sized([ui.available_width(), 28.0], button).clicked() {
        ask.push(Do::Work);
    }
}

fn outcome_ui(
    ui: &mut egui::Ui,
    study: &Study,
    o: &Outcome,
    state: &mut FeaState,
    bodies: &[Body],
    ask: &mut Vec<Do>,
) {
    if !crate::ui::section(ui, tr("Outcome")) {
        return;
    }
    let pal = crate::ui::palette(ui.ctx());
    for n in &o.notes {
        ui.add(egui::Label::new(RichText::new(tr_said(n)).color(pal.warn).small()).wrap());
    }
    crate::ui::rows(ui, "study_figures", |ui| {
        for f in &o.figures {
            ui.add(egui::Label::new(RichText::new(tr(f.name)).weak()).wrap());
            ui.add(egui::Label::new(tr_said(&f.value)).wrap());
            ui.end_row();
        }
    });
    let mut redraw = false;
    if !o.modes.is_empty() {
        egui::Grid::new("study_modes").striped(true).show(ui, |ui| {
            let heads: &[&str] = match o.kind {
                Kind::Buckling => &["#", "times the loads"],
                _ if o.model == As::Solid => &["#", "Hz", "mass X", "Y", "Z"],
                _ => &["#", "Hz"],
            };
            heads.iter().for_each(|h| drop(ui.weak(tr(h))));
            ui.end_row();
            for (k, (f, m)) in o.modes.iter().enumerate() {
                let on = state.shape == k;
                let a = ui.selectable_label(on, format!("{}", k + 1)).clicked();
                if ui.selectable_label(on, short(*f)).clicked() || a {
                    state.shape = k;
                    redraw = true;
                }
                if heads.len() > 2 {
                    m.iter()
                        .for_each(|m| drop(ui.label(format!("{:.0}%", m * 100.0))));
                }
                ui.end_row();
            }
        });
    }
    ui.horizontal_wrapped(|ui| {
        ui.checkbox(&mut state.on, tr("Show"));
        redraw |= ui.checkbox(&mut state.lines, tr("Elements")).changed();
        if moving(o) {
            redraw |= ui.checkbox(&mut state.swing, tr("Moving")).changed();
        }
        redraw |= (ui.checkbox(&mut state.others, tr("Other bodies")))
            .on_hover_text(tr("the rest of the model beside the studied body"))
            .changed();
    });
    let has = measures(o);
    if has.first() != Some(&Measure::Shape) {
        crate::ui::rows(ui, "study_shown", |ui| {
            ui.label(tr("Colours"));
            let was = state.measure;
            choice(ui, "study_measure", &mut state.measure, &has, &|m| {
                m.label()
            });
            redraw |= was != state.measure;
            ui.end_row();
            let two = o.kind.still();
            if two && o.skins.first().is_some_and(|s| s.moves.len() > 1) {
                ui.label(tr("State"));
                let was = state.shape;
                choice(ui, "study_shape", &mut state.shape, &[0, 1], &|k| {
                    ["Under load", "Unloaded again"][k.min(1)]
                });
                redraw |= was != state.shape;
                ui.end_row();
            }
        });
    }
    if let Some(f) = &o.found {
        shaping::found_ui(ui, f, ask);
    }
    if o.skins.iter().any(|s| !s.moves.is_empty()) {
        ui.horizontal(|ui| {
            ui.label(tr("Bent"));
            let s = egui::Slider::new(&mut state.bend, 0.0..=4.0).show_value(false);
            redraw |= ui
                .add(s)
                .on_hover_text(tr("How much larger than it is the movement is drawn"))
                .changed();
        });
    }
    if o.path.len() > 2 {
        path_ui(ui, &o.path);
    }
    if o.times.len() > 1 && !state.swing {
        ui.horizontal(|ui| {
            ui.label(tr("Moment"));
            let last = o.times.len() - 1;
            let at = state.shape.min(last);
            let s = egui::Slider::new(&mut state.shape, 0..=last)
                .custom_formatter(|k, _| format!("{} ms", short(o.times[(k as usize).min(last)])));
            redraw |= ui.add(s).changed() || at != state.shape;
        });
    }
    if o.curve.len() > 2 {
        shaking::curve_ui(ui, o, state.measure);
    }
    if !o.reactions.is_empty() || !o.heat.is_empty() {
        ui.weak(tr(if o.heat.is_empty() {
            "Forces of the supports (N)"
        } else {
            "Heat flowing in (W)"
        }));
        crate::ui::rows(ui, "study_forces", |ui| {
            for (k, f) in o.held() {
                ui.label(
                    study
                        .acts
                        .get(k)
                        .map_or(String::new(), |a| a.on_said(bodies, study)),
                );
                ui.label(f.map(short).join("  "));
                ui.end_row();
            }
            for (k, q) in &o.heat {
                ui.label(
                    study
                        .acts
                        .get(*k)
                        .map_or(String::new(), |a| a.on_said(bodies, study)),
                );
                ui.label(short(*q));
                ui.end_row();
            }
        });
    }
    if !o.bolts.is_empty() {
        egui::Grid::new("study_bolts").striped(true).show(ui, |ui| {
            for h in ["Bolts", "tight (N)", "loaded (N)", "of its yield"] {
                ui.weak(tr(h));
            }
            ui.end_row();
            for b in &o.bolts {
                let name = study
                    .acts
                    .get(b.act)
                    .map_or(String::new(), |a| a.on_said(bodies, study));
                let text = RichText::new(format!("{:.0}%", 100.0 * b.used));
                let hot = b.used > 0.9;
                ui.label(name).on_hover_text(tr(match b.screwed {
                    true => "screwed into the last body",
                    false => "with a nut",
                }));
                ui.label(short(b.tight.round()));
                ui.label(short(b.loaded.round()));
                ui.label(if hot { text.color(pal.warn) } else { text });
                ui.end_row();
            }
        });
    }
    if o.export.is_some() {
        ui.horizontal_wrapped(|ui| {
            if ui.button(tr("Export CalculiX .inp…")).clicked() {
                ask.push(Do::Export(true));
            }
            if ui.button(tr("Export VTK…")).clicked() {
                ask.push(Do::Export(false));
            }
        });
    }
    if redraw {
        ask.push(Do::Redraw);
    }
}

/// The load against the movement, for what yields.
fn path_ui(ui: &mut egui::Ui, path: &[[f64; 2]]) {
    let pal = crate::ui::palette(ui.ctx());
    let size = egui::vec2(ui.available_width().min(320.0), 110.0);
    let (rect, resp) = ui.allocate_exact_size(size, egui::Sense::hover());
    let plot = Rect::from_min_max(
        rect.min + egui::vec2(38.0, 8.0),
        rect.max - egui::vec2(8.0, 20.0),
    );
    let painter = ui.painter_at(rect);
    let most = path
        .iter()
        .fold([1e-12f64; 2], |a, p| [a[0].max(p[0]), a[1].max(p[1])]);
    let at = |p: [f64; 2]| {
        let (x, y) = ((p[1] / most[1]) as f32, (p[0] / most[0]) as f32);
        Pos2::new(
            plot.left() + x * plot.width(),
            plot.bottom() - y * plot.height(),
        )
    };
    let font = egui::FontId::proportional(10.5);
    for k in 0..=2 {
        let v = k as f64 / 2.0;
        let y = at([v * most[0], 0.0]).y;
        painter.line_segment(
            [Pos2::new(plot.left(), y), Pos2::new(plot.right(), y)],
            Stroke::new(1.0, pal.border),
        );
        let text = format!("{:.0}%", 100.0 * v * most[0]);
        painter.text(
            Pos2::new(plot.left() - 5.0, y),
            egui::Align2::RIGHT_CENTER,
            text,
            font.clone(),
            pal.text_dim,
        );
    }
    let text = tf!("movement, up to {} mm", short(most[1]));
    painter.text(
        Pos2::new(plot.right(), rect.bottom()),
        egui::Align2::RIGHT_BOTTOM,
        text,
        font.clone(),
        pal.text_dim,
    );
    let line: Vec<Pos2> = path.iter().map(|p| at(*p)).collect();
    painter.add(egui::Shape::line(
        line.clone(),
        Stroke::new(2.0, pal.accent),
    ));
    if let Some(p) = resp.hover_pos() {
        let near = (0..path.len()).min_by(|a, b| {
            (line[*a].x - p.x)
                .abs()
                .total_cmp(&(line[*b].x - p.x).abs())
        });
        if let Some(k) = near {
            painter.circle_filled(line[k], 4.0, pal.accent);
            resp.on_hover_text_at_pointer(tf!(
                "{}% of the loads: {} mm",
                short(100.0 * path[k][0]),
                short(path[k][1])
            ));
        }
    }
}

fn what_ui(ui: &mut egui::Ui, study: &mut Study, bodies: &[Body]) {
    if !crate::ui::section(ui, tr("Study")) {
        return;
    }
    let name = |id: u64| bodies.iter().find(|b| b.id == id).map_or("?", |b| &b.name);
    crate::ui::rows(ui, "study_what", |ui| {
        crate::ui::named(ui, tr("Body"));
        crate::ui::list(ui, "study_body", 168.0)
            .selected_text(name(study.body))
            .show_ui(ui, |ui| {
                let own = study.body;
                for b in bodies.iter().filter(|b| b.visible || b.id == own) {
                    if ui
                        .selectable_value(&mut study.body, b.id, &b.name)
                        .changed()
                    {
                        study.acts.clear();
                        study.spin = None;
                    }
                }
            });
        ui.end_row();
        crate::ui::named(ui, tr("Looks for"));
        choice(ui, "study_kind", &mut study.kind, &Kind::ALL, &|k| {
            k.label()
        });
        ui.end_row();
        crate::ui::named(ui, tr("Taken as"));
        choice(ui, "study_as", &mut study.model, &As::ALL, &|k| k.label());
        ui.end_row();
        match study.model {
            As::Solid => {
                crate::ui::named(ui, tr("With others"));
                choice(ui, "study_join", &mut study.join, &Join::ALL, &|k| {
                    k.label()
                });
                ui.end_row();
                if study.join == Join::Touching {
                    crate::ui::named(ui, tr("Friction"))
                        .on_hover_text(tr("Dry steel on steel 0.15 to 0.2, oiled 0.1, steel on aluminium 0.2; 0: none"));
                    number(ui, &mut study.friction, 0.01, [0.0, 2.0]);
                    ui.end_row();
                }
            }
            As::Thin => {
                ui.label(tr("Wall (mm)")).on_hover_text(tr(
                    "The thickness given to a surface; 0: a solid's own, measured",
                ));
                number(ui, &mut study.thick, 0.05, [0.0, 1e4]);
                ui.end_row();
            }
            As::Beams => {
                crate::ui::named(ui, tr("Joints"));
                ui.checkbox(&mut study.pinned, tr("pinned (a truss)"));
                ui.end_row();
            }
        }
        if study.model != As::Beams {
            crate::ui::named(ui, tr("Element size (mm)")).on_hover_text(tr("0: by the body"));
            number(ui, &mut study.size, 0.05, [0.0, 1e4]);
            ui.end_row();
        }
        if matches!(study.kind, Kind::Modes | Kind::Buckling) || study.kind.shaken() {
            crate::ui::named(ui, tr("How many modes"));
            ui.add(egui::DragValue::new(&mut study.count).range(1..=40));
            ui.end_row();
        }
    });
}

fn stuff_ui(ui: &mut egui::Ui, study: &mut Study) {
    if !crate::ui::section(ui, tr("Material")) {
        return;
    }
    let s = &mut study.stuff;
    egui::ComboBox::from_id_salt("study_stuff")
        .selected_text(tr(&s.name))
        .width(250.0)
        .show_ui(ui, |ui| {
            for (k, name) in Stuff::names().enumerate() {
                if ui.selectable_label(s.name == name, tr(name)).clicked() {
                    *s = Stuff::at(k);
                }
            }
        });
    let kind = study.kind;
    egui::CollapsingHeader::new(tr("Its figures"))
        .id_salt("study_figures_of")
        .show(ui, |ui| {
            crate::ui::rows(ui, "study_stuff_rows", |ui| {
                let mut row = |label: &str, v: &mut f64, speed: f64, range: [f64; 2]| {
                    ui.label(tr(label));
                    number(ui, v, speed, range);
                    ui.end_row();
                };
                row("Stiffness E (MPa)", &mut s.young, 100.0, [1.0, 1e7]);
                row("Poisson's ratio ν", &mut s.poisson, 0.005, [0.0, 0.49]);
                let mut dense = s.density * 1e9;
                row("Density (g/cm³)", &mut dense, 0.01, [0.0, 100.0]);
                if (dense * 1e-9 - s.density).abs() > 1e-18 {
                    s.density = dense * 1e-9;
                }
                row("Yield strength (MPa)", &mut s.yields, 1.0, [0.1, 1e5]);
                row("Tensile strength (MPa)", &mut s.breaks, 1.0, [0.1, 1e5]);
                if study.yields {
                    row(
                        "Stiffness beyond yield (MPa)",
                        &mut s.hardens,
                        10.0,
                        [0.0, 1e6],
                    );
                }
                if study.life.is_some() {
                    row(
                        "Amplitude it endures (MPa; 0: by its strength)",
                        &mut s.endures,
                        1.0,
                        [0.0, 1e5],
                    );
                }
                if study.warm.is_some() {
                    row(
                        "Growth (millionths a degree)",
                        &mut s.grows,
                        0.1,
                        [0.0, 1e4],
                    );
                }
                if kind == Kind::Heat || study.warm.is_some() {
                    row("Conductivity (W/(m·K))", &mut s.conducts, 0.5, [1e-3, 1e4]);
                }
            });
        });
}

fn acts_ui(
    ui: &mut egui::Ui,
    study: &mut Study,
    bodies: &[Body],
    state: &mut FeaState,
    joints: usize,
    ask: &mut Vec<Do>,
) {
    if !crate::ui::section(ui, tr("Supports and loads")) {
        return;
    }
    let pal = crate::ui::palette(ui.ctx());
    if study.acts.is_empty() {
        let text = match study.model {
            As::Beams => "Choose a joint below or pick a member's face, then hold it or load it.",
            As::Thin => "Pick a face or a border edge, then hold it or load it.",
            As::Solid => "Pick a face (Select faces, F2), then hold it or load it.",
        };
        ui.add(egui::Label::new(RichText::new(tr(text)).color(pal.text_dim).small()).wrap());
    }
    for (k, a) in study.acts.iter().enumerate() {
        let on = state.act == Some(k);
        let text = format!("{}: {}", said(&a.what), a.on_said(bodies, study));
        if ui
            .add(egui::Button::selectable(on, text).truncate())
            .clicked()
        {
            state.act = (!on).then_some(k);
        }
    }
    if let Some(k) = state.act {
        if let Some(a) = study.acts.get_mut(k) {
            act_ui(ui, a);
            if ui.button(tr("Remove")).clicked() {
                ask.push(Do::Remove(k));
            }
        }
    }
    if study.model == As::Beams && joints > 0 {
        state.joint = state.joint.min(joints - 1);
        ui.horizontal(|ui| {
            ui.label(tr("On joint"));
            egui::ComboBox::from_id_salt("study_joint")
                .selected_text(format!("{}", state.joint + 1))
                .width(56.0)
                .show_ui(ui, |ui| {
                    for k in 0..joints {
                        ui.selectable_value(&mut state.joint, k, format!("{}", k + 1));
                    }
                });
        });
    }
    let mut add = |ui: &mut egui::Ui, name: &str, all: &[(&str, What)]| {
        ui.menu_button(tr(name), |ui| {
            for (label, w) in all {
                if ui.button(tr(label)).clicked() {
                    ask.push(Do::Add(*w));
                    ui.close();
                }
            }
        });
    };
    let (mut bolt, mut kept) = (false, false);
    ui.horizontal_wrapped(|ui| {
        if study.kind != Kind::Heat {
            add(
                ui,
                "+ Hold",
                &[
                    ("Fixed", What::Fixed),
                    (
                        "Sliding: a flat face on its plane, a round one on its axis",
                        What::Slides { end: false },
                    ),
                    ("Held along axes", What::Held([false, false, true])),
                ],
            );
            if study.kind != Kind::Modes {
                let loads = [
                    ("Force", What::Force([0.0, 0.0, -1000.0])),
                    ("Pressure", What::Pressure(1.0)),
                    ("Torque", What::Torque(10.0)),
                    ("Bearing load", What::Bearing([0.0, 0.0, -1000.0])),
                ];
                add(
                    ui,
                    "+ Load",
                    if study.model == As::Beams {
                        &loads[..1]
                    } else {
                        &loads
                    },
                );
            }
        }
        if study.kind == Kind::Heat || matches!(study.warm, Some(Warm::Flow(_))) {
            add(
                ui,
                "+ Heat",
                &[
                    ("Temperature", What::Temperature(100.0)),
                    ("Heat flowing in", What::Heat(10.0)),
                    ("Convection", What::Convection(25.0, 20.0)),
                ],
            );
        }
        if study.kind == Kind::Static && study.model == As::Solid {
            let tip = "Through the picked round hole, where its head stands, and the one in line with it in the next body";
            bolt = ui.button(tr("+ Bolt")).on_hover_text(tr(tip)).clicked();
        }
        if study.kind == Kind::Shape {
            let tip = "The body stays as it is under the picked face, as it does under those held and loaded";
            kept = ui.button(tr("+ Stays")).on_hover_text(tr(tip)).clicked();
        }
    });
    if bolt {
        ask.push(Do::Bolt);
    }
    if kept {
        ask.push(Do::Add(What::Kept));
    }
}

fn act_ui(ui: &mut egui::Ui, a: &mut Act) {
    let three = |ui: &mut egui::Ui, v: &mut [f64; 3]| {
        ui.horizontal(|ui| {
            for (v, k) in v.iter_mut().zip(["X", "Y", "Z"]) {
                ui.weak(k);
                number(ui, v, 10.0, [-1e12, 1e12]);
            }
        });
    };
    let one = |ui: &mut egui::Ui, label: &str, v: &mut f64, speed: f64| {
        ui.horizontal(|ui| {
            ui.label(tr(label));
            number(ui, v, speed, [-1e12, 1e12]);
        });
    };
    match &mut a.what {
        What::Fixed => {}
        What::Slides { end } => {
            ui.checkbox(end, tr("a round face held along its axis too"));
        }
        What::Held(on) => {
            ui.horizontal(|ui| {
                for (v, k) in on.iter_mut().zip(["X", "Y", "Z"]) {
                    ui.checkbox(v, k);
                }
            });
        }
        What::Force(v) | What::Bearing(v) => {
            ui.label(tr("Force (N)"));
            three(ui, v);
        }
        What::Pressure(p) => one(ui, "Pressure (MPa)", p, 0.1),
        What::Torque(t) => one(ui, "Torque (N·m)", t, 0.5),
        What::Temperature(t) => one(ui, "Temperature (°C)", t, 1.0),
        What::Heat(q) => one(ui, "Heat in (W)", q, 0.5),
        What::Convection(h, t) => {
            one(ui, "h (W/(m²·K))", h, 1.0);
            one(ui, "at (°C)", t, 1.0);
            *h = h.max(0.0);
        }
        What::Bolt(b) => bolt_ui(ui, b),
        What::Kept => {}
    }
}

/// A bolt's size, class and tightness.
fn bolt_ui(ui: &mut egui::Ui, b: &mut Screw) {
    crate::ui::rows(ui, "study_bolt", |ui| {
        crate::ui::named(ui, tr("Size (M)"));
        number(ui, &mut b.size, 0.5, [0.5, 200.0]);
        ui.end_row();
        crate::ui::named(ui, tr("Strength class"));
        choice(ui, "study_bolt_class", &mut b.class, &Class::ALL, &|c| {
            c.label()
        });
        ui.end_row();
        crate::ui::named(ui, tr("Tightened to (N)"))
            .on_hover_text(tr("0: seven tenths of what it yields at"));
        number(ui, &mut b.force, 100.0, [0.0, 1e9]);
        ui.end_row();
        crate::ui::named(ui, tr("Seat diameter (mm)")).on_hover_text(tr(
            "Of its head and nut, or of the washers under them; 0: one and a half times its size",
        ));
        number(ui, &mut b.seat, 0.5, [0.0, 1e4]);
        ui.end_row();
    });
    let about = tf!(
        "{} N, by a torque of about {} N·m",
        short(b.preload().round()),
        short((10.0 * b.torque()).round() / 10.0)
    );
    ui.label(RichText::new(about).small().weak())
        .on_hover_text(tr(
            "For bolts as delivered, lightly oiled; greased ones need a quarter less",
        ));
}

/// The gravities there are to choose from.
const DOWN: [(&str, [f64; 3]); 5] = [
    ("None", [0.0; 3]),
    ("Down (−Z)", [0.0, 0.0, -9.81]),
    ("Along −Y", [0.0, -9.81, 0.0]),
    ("Along +Y", [0.0, 9.81, 0.0]),
    ("Along −X", [-9.81, 0.0, 0.0]),
];

fn whole_ui(ui: &mut egui::Ui, study: &mut Study, ask: &mut Vec<Do>) {
    if study.kind == Kind::Modes || study.kind.shaken() {
        return;
    }
    if !crate::ui::section(ui, tr("On the whole body")) {
        return;
    }
    if study.kind == Kind::Heat {
        ui.horizontal(|ui| {
            ui.label(tr("Heat made inside (W)"));
            number(ui, &mut study.made, 0.5, [-1e9, 1e9]);
        });
        return;
    }
    crate::ui::rows(ui, "study_whole", |ui| {
        ui.label(tr("Weight"));
        let own = DOWN.iter().find(|d| d.1 == study.gravity);
        egui::ComboBox::from_id_salt("study_gravity")
            .selected_text(tr(own.map_or("Other", |d| d.0)))
            .show_ui(ui, |ui| {
                for (name, g) in DOWN {
                    ui.selectable_value(&mut study.gravity, g, tr(name));
                }
            });
        ui.end_row();
        if study.model != As::Beams {
            ui.label(tr("Turning (1/min)"));
            ui.horizontal(|ui| {
                match &mut study.spin {
                    Some(s) => {
                        number(ui, &mut s.speed, 10.0, [0.0, 1e7]);
                    }
                    None => {
                        ui.weak(tr("none"));
                    }
                }
                if ui
                    .button(tr("Axis from the face"))
                    .on_hover_text(tr("It turns about the picked round face's axis"))
                    .clicked()
                {
                    ask.push(Do::Spin);
                }
                if study.spin.is_some() && ui.small_button("×").clicked() {
                    study.spin = None;
                }
            });
            ui.end_row();
            ui.label(tr("Warmth"));
            let mut way = match study.warm {
                None => 0,
                Some(Warm::Even(_)) => 1,
                Some(Warm::Flow(_)) => 2,
            };
            let was = way;
            let ways: &[usize] = if study.model == As::Solid {
                &[0, 1, 2]
            } else {
                &[0, 1]
            };
            choice(ui, "study_warm", &mut way, ways, &|k| {
                ["None", "The same everywhere", "By heat conditions"][k.min(2)]
            });
            if way != was {
                study.warm = [None, Some(Warm::Even(50.0)), Some(Warm::Flow(20.0))][way];
            }
            ui.end_row();
            match &mut study.warm {
                Some(Warm::Even(t)) => {
                    ui.label(tr("Warmer by (°C)"));
                    number(ui, t, 1.0, [-300.0, 3000.0]);
                    ui.end_row();
                }
                Some(Warm::Flow(t)) => {
                    ui.label(tr("Free of stress at (°C)"));
                    number(ui, t, 1.0, [-300.0, 3000.0]);
                    ui.end_row();
                }
                None => {}
            }
        }
    });
    if !study.kind.still() {
        return;
    }
    if study.model == As::Solid && study.join == Join::Alone {
        ui.checkbox(&mut study.yields, tr("The material may yield")).on_hover_text(tr(
            "Follows the load step by step beyond the yield strength: where it yields, whether it gives way, and what stays bent",
        ));
    }
    let mut lasts = study.life.is_some();
    if ui
        .checkbox(&mut lasts, tr("How long it lasts (fatigue)"))
        .on_hover_text(tr("The load comes and goes: how often that is borne"))
        .changed()
    {
        study.life = lasts.then(Wear::default);
    }
    if let Some(w) = &mut study.life {
        wear_ui(ui, w);
    }
}

fn wear_ui(ui: &mut egui::Ui, w: &mut Wear) {
    let pick =
        |ui: &mut egui::Ui, id: &str, v: &mut String, all: &[(&'static str, &'static str)]| {
            let now = all.iter().find(|a| a.0 == v).map_or("", |a| a.1);
            crate::ui::list(ui, id, 168.0)
                .selected_text(tr(now))
                .show_ui(ui, |ui| {
                    for (code, name) in all {
                        if ui.selectable_label(v == code, tr(name)).clicked() {
                            *v = code.to_string();
                        }
                    }
                });
        };
    crate::ui::rows(ui, "study_wear", |ui| {
        ui.label(tr("Load goes between"))
            .on_hover_text(tr("Shares of the loads above: 0 and 1, it is put on and taken off; −1 and 1, it turns round"));
        ui.horizontal(|ui| {
            for v in &mut w.course {
                number(ui, v, 0.05, [-10.0, 10.0]);
            }
            if ui
                .small_button("+")
                .on_hover_text(tr("Another turn of a load's course"))
                .clicked()
            {
                w.course.push(0.0);
            }
            if w.course.len() > 2 && ui.small_button("−").clicked() {
                w.course.pop();
            }
        });
        ui.end_row();
        ui.label(tr("Should last (times)"));
        number(ui, &mut w.wanted, 1000.0, [1.0, 1e15]);
        ui.end_row();
        ui.label(tr("Surface"));
        pick(
            ui,
            "study_surface",
            &mut w.surface,
            &[
                ("polished", "Polished"),
                ("ground", "Ground"),
                ("machined", "Machined"),
                ("rolled", "Hot rolled"),
                ("forged", "As forged"),
            ],
        );
        ui.end_row();
        ui.label(tr("Mean stress"));
        pick(
            ui,
            "study_mean",
            &mut w.mean,
            &[
                ("goodman", "By Goodman"),
                ("gerber", "By Gerber"),
                ("soderberg", "By Soderberg"),
                ("none", "Not counted"),
            ],
        );
        ui.end_row();
        ui.label(tr("Parts that last"));
        egui::ComboBox::from_id_salt("study_sure")
            .selected_text(format!("{} %", short(w.sure * 100.0)))
            .show_ui(ui, |ui| {
                for (s, _) in strength::SURE {
                    ui.selectable_value(&mut w.sure, s, format!("{} %", short(s * 100.0)));
                }
            });
        ui.end_row();
    });
}

mod demos;
mod shaking;
mod shaping;
