//! Modify ▸ Scans: clouds of points from a scanner opened beside the model, cleaned, laid over
//! one another and onto a body, and made a mesh of (see [`crate::scans`]). The scans are not
//! kept in the project; the mesh made of them is a body like others.

use super::NurbixApp;
use crate::files::PALETTE;
use crate::gpu::{Instance, Instanced};
use crate::i18n::{tf, tr, tr_said};
use crate::model::{pick_hit, Built, Geometry};
use crate::scans::{self, Laid, Make, Unit};
use crate::ui::{self, icons, icons::Icon};
use eframe::egui::{self, Color32, Pos2, Rect};
use nurbix_mesh::scan::join::Place;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use std::path::PathBuf;
use std::sync::Arc;

/// How many points of a scan are drawn at most.
const DRAWN: usize = 500_000;

/// A scan and how it is shown.
#[derive(Clone)]
struct Row {
    laid: Laid,
    shown: bool,
    color: [f32; 3],
    /// A small triangle for each point drawn.
    dots: Arc<Built>,
}

/// Three places on what is moved and the same three on what stays, clicked in turn.
#[derive(Default)]
struct Pairs {
    /// The scan moved; all of them, onto a body, without one.
    which: Option<usize>,
    from: Vec<Vec3>,
    to: Vec<Vec3>,
}

#[derive(Default)]
pub struct ScansState {
    pub open: bool,
    rows: Vec<Row>,
    /// The scans as they were before each step.
    was: Vec<Vec<Row>>,
    /// What the files' numbers are; told by their size without it.
    unit: Option<Unit>,
    stray: Option<f64>,
    thin: Option<f64>,
    make: Option<Make>,
    pairs: Option<Pairs>,
    said: String,
}

/// What is asked for in the window.
enum Ask {
    Open,
    Undo,
    Unit(Unit),
    Drop(usize),
    Turn(usize),
    Clean,
    Thin,
    Gather,
    OntoBody(bool),
    Pairs(Option<usize>),
    Make,
    Compare,
}

/// A triangle at each point, turned as the surface there, as large as the points are apart.
fn dots(l: &Laid) -> Arc<Built> {
    let n = l.scan.points.len();
    let (scan, space) = match n > DRAWN {
        true => {
            let step = l.spacing * (n as f64 / DRAWN as f64).sqrt();
            (Arc::new(l.scan.thinned(step)), step)
        }
        false => (l.scan.clone(), l.spacing),
    };
    let ways = scan.normals.as_deref().unwrap_or_default();
    let mut m = TriMesh::default();
    m.vertices.reserve(3 * scan.points.len());
    m.normals.reserve(3 * scan.points.len());
    for (p, n) in scan.points.iter().zip(ways) {
        let u = match n.x.abs() < 0.7 {
            true => n.cross(Vec3::new(1.0, 0.0, 0.0)),
            false => n.cross(Vec3::new(0.0, 1.0, 0.0)),
        };
        let u = u * (1.0 / u.length().max(1e-12));
        let v = n.cross(u);
        let r = 0.62 * space;
        let k = m.vertices.len() as u32;
        m.vertices.push(*p + u * r);
        m.vertices.push(*p + u * (-0.5 * r) + v * (0.866 * r));
        m.vertices.push(*p + u * (-0.5 * r) + v * (-0.866 * r));
        m.normals.extend([*n; 3]);
        m.triangles.push([k, k + 1, k + 2]);
    }
    let bounds = m.bounds().unwrap_or((Vec3::ZERO, Vec3::ZERO));
    let mut built = Built::empty();
    built.mesh = Arc::new(m);
    built.bounds = bounds;
    Arc::new(built)
}

fn a_color(k: usize) -> [f32; 3] {
    PALETTE[(k + 1) % PALETTE.len()]
}

/// Rows of what was worked out, those alike drawn as they were.
fn rows(laid: Vec<Laid>, old: &[Row], first: usize) -> Vec<Row> {
    (laid.into_iter().enumerate())
        .map(|(k, laid)| {
            let same = old.iter().find(|o| Arc::ptr_eq(&o.laid.scan, &laid.scan));
            let before = same.or(old.get(k).filter(|o| o.laid.name == laid.name));
            Row {
                shown: before.is_none_or(|o| o.shown),
                color: before.map_or_else(|| a_color(first + k), |o| o.color),
                dots: same.map_or_else(|| dots(&laid), |o| o.dots.clone()),
                laid,
            }
        })
        .collect()
}

impl ScansState {
    /// The scans shown.
    fn laid(&self) -> Vec<Laid> {
        self.rows
            .iter()
            .filter(|r| r.shown)
            .map(|r| r.laid.clone())
            .collect()
    }

    fn step(&mut self, next: Vec<Row>) {
        self.was.push(std::mem::replace(&mut self.rows, next));
        if self.was.len() > 20 {
            self.was.remove(0);
        }
        self.pairs = None;
    }

    /// The scans shown replaced by what was made of them.
    fn changed(&mut self, made: Vec<Row>) {
        let mut made = made.into_iter();
        let next = self.rows.iter().filter_map(|r| match r.shown {
            true => made.next(),
            false => Some(r.clone()),
        });
        let next = next.collect();
        self.step(next);
    }

    /// The middle and the size of what is shown.
    fn bounds(&self) -> Option<(Vec3, Vec3)> {
        let all = self.rows.iter().filter(|r| r.shown).flat_map(|r| {
            let (a, b) = r.dots.bounds;
            (0..8).map(move |c| {
                let of = |k: usize, x: f64, y: f64| if c >> k & 1 == 0 { x } else { y };
                let p = Vec3::new(of(0, a.x, b.x), of(1, a.y, b.y), of(2, a.z, b.z));
                r.laid.place.point(p)
            })
        });
        all.fold(None, |b: Option<(Vec3, Vec3)>, p| {
            let (lo, hi) = b.unwrap_or((p, p));
            Some((
                Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
                Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
            ))
        })
    }
}

/// "0.28", "12.5": a length with the places that say something.
fn short(v: f64) -> String {
    match v.abs() {
        a if a >= 100.0 => format!("{v:.0}"),
        a if a >= 10.0 => format!("{v:.1}"),
        a if a >= 0.1 => format!("{v:.2}"),
        _ => format!("{v:.4}"),
    }
}

/// "1 250 000" for a count.
fn counted(n: usize) -> String {
    let d = n.to_string();
    let mut out = String::new();
    for (k, c) in d.chars().enumerate() {
        if k > 0 && (d.len() - k).is_multiple_of(3) {
            out.push('\u{2009}');
        }
        out.push(c);
    }
    out
}

impl NurbixApp {
    /// Whether scans lie in the view.
    pub(super) fn scans_shown(&self) -> Option<(Vec3, Vec3)> {
        self.scans.bounds().filter(|_| self.scans.open)
    }

    /// What the scans add to the view.
    pub(super) fn scans_drawn(&self) -> Vec<Instanced> {
        let s = &self.scans;
        (s.rows.iter())
            .filter(|r| s.open && r.shown)
            .map(|r| {
                let p = &r.laid.place;
                let t = [p.t.x, p.t.y, p.t.z];
                let row = |i: usize| {
                    let [a, b, c] = p.r[i].map(|v| v as f32);
                    [a, b, c, t[i] as f32]
                };
                let [x, y, z] = r.color;
                Instanced {
                    built: r.dots.clone(),
                    instances: vec![Instance {
                        rows: [row(0), row(1), row(2)],
                        color: [x, y, z, 1.0],
                        edge: [0.0; 4],
                        skin: [0; 2],
                    }],
                }
            })
            .collect()
    }

    /// Opens scanners' files in the window, in the background.
    pub(super) fn scans_open(&mut self, paths: Vec<PathBuf>) {
        self.scans.open = true;
        let unit = self.scans.unit;
        self.run_task(tr("Reading the scans").into(), &[], move || {
            let mut all = Vec::new();
            let mut wrong = None;
            for p in &paths {
                match scans::read(p, unit) {
                    Ok(l) => all.extend(rows(l, &[], all.len())),
                    Err(e) => {
                        let name = p.file_name().map(|n| n.to_string_lossy().into_owned());
                        wrong = Some((name.unwrap_or_default(), e));
                    }
                }
            }
            Box::new(move |app| app.scans_take(all, wrong))
        });
    }

    fn scans_take(&mut self, mut new: Vec<Row>, wrong: Option<(String, String)>) {
        let first = self.scans.rows.is_empty();
        let n = self.scans.rows.len();
        for (k, r) in new.iter_mut().enumerate() {
            r.color = a_color(n + k);
        }
        let points: usize = new.iter().map(|r| r.laid.scan.points.len()).sum();
        let metres = new.iter().any(|r| r.laid.unit == Some(1000.0)) && self.scans.unit.is_none();
        self.scans.said = match &wrong {
            Some((name, e)) => tf!("{}: {}", name, tr_said(e)),
            None if metres => {
                tr("The numbers are so small that they were taken for metres.").into()
            }
            None => String::new(),
        };
        self.status = match wrong {
            Some((name, e)) => tf!("{}: {}", name, tr_said(&e)),
            None => tf!("{} scans with {} points", new.len(), counted(points)),
        };
        if new.is_empty() {
            return;
        }
        let mut next = self.scans.rows.clone();
        next.append(&mut new);
        self.scans.step(next);
        self.scans.make = None;
        self.scans.thin = None;
        self.upload_pending = true;
        if first {
            self.fit_view();
        }
    }

    /// Something made of the scans shown in the background, as one step that can be undone.
    fn scans_work(
        &mut self,
        label: &str,
        work: impl FnOnce(&[Laid]) -> Result<(Vec<Laid>, String), String> + Send + 'static,
    ) {
        let laid = self.scans.laid();
        let old: Vec<Row> = self
            .scans
            .rows
            .iter()
            .filter(|r| r.shown)
            .cloned()
            .collect();
        self.run_task(tr(label).into(), &[], move || {
            let got = work(&laid).map(|(l, said)| (rows(l, &old, 0), said));
            Box::new(move |app| match got {
                Ok((made, said)) => {
                    app.scans.changed(made);
                    app.status = said.clone();
                    app.scans.said = said;
                    app.upload_pending = true;
                }
                Err(e) => {
                    app.scans.said = tr_said(&e);
                    app.status = tr_said(&e);
                }
            })
        });
    }

    fn scans_clean(&mut self) {
        let times = self.scans.stray.unwrap_or(3.0);
        self.scans_work("Stray points", move |all| {
            let n: usize = all.iter().map(|l| l.scan.points.len()).sum();
            let all: Vec<Laid> = all.iter().map(|l| l.with(l.scan.cleaned(times))).collect();
            let left: usize = all.iter().map(|l| l.scan.points.len()).sum();
            Ok((all, tf!("{} stray points taken away", counted(n - left))))
        });
    }

    fn scans_thin(&mut self, step: f64) {
        self.scans_work("Fewer points", move |all| {
            let all: Vec<Laid> = all.iter().map(|l| l.with(l.scan.thinned(step))).collect();
            let left: usize = all.iter().map(|l| l.scan.points.len()).sum();
            Ok((all, tf!("{} points left", counted(left))))
        });
    }

    pub(super) fn scans_gather(&mut self) {
        self.scans_work("Scans laid over one another", |all| {
            let out = scans::gather(all);
            let lost = out.iter().skip(1).filter(|l| l.fit.is_none()).count();
            let worst = out
                .iter()
                .filter_map(|l| l.fit)
                .map(|f| f.rms)
                .fold(0.0, f64::max);
            let either = out.iter().filter_map(|l| l.fit).any(|f| f.either());
            let said = match lost {
                0 if either => tf!(
                    "The scans lie within {} mm of one another, but may lie otherwise too: look whether they lie right",
                    short(worst)
                ),
                0 => tf!("The scans lie within {} mm of one another", short(worst)),
                n => tf!(
                    "No place was found for {} scans: lay them on by three places",
                    n
                ),
            };
            Ok((out, said))
        });
    }

    /// The body scans are brought onto: the one selected, or the only one there is.
    fn scans_body(&self) -> Option<u64> {
        let solid = |id: &u64| (self.cache.get(*id)).is_some_and(|b| !b.mesh.triangles.is_empty());
        self.selected.filter(solid).or_else(|| {
            let mut all = self
                .bodies
                .iter()
                .filter(|b| b.visible)
                .map(|b| b.id)
                .filter(solid);
            all.next().filter(|_| all.next().is_none())
        })
    }

    pub(super) fn scans_onto(&mut self, near: bool) {
        let Some(id) = self.scans_body() else {
            self.scans.said = tr("Select the body the scans are brought onto").into();
            return;
        };
        let Some(body) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let (name, wx) = (body.name.clone(), body.world_xform());
        let Some(built) = self.cache.get(id).cloned() else {
            return;
        };
        self.scans_work("Scans onto the body", move |all| {
            let mut mesh = (*built.mesh).clone();
            mesh.vertices.iter_mut().for_each(|v| *v = wx.point(*v));
            let out = scans::onto(all, &scans::sampled(&mesh, 150_000), near)?;
            let f = out.iter().find_map(|l| l.fit);
            let (rms, share) = f.map_or((0.0, 0.0), |f| (f.rms, 100.0 * f.share));
            let said = tf!(
                "{}% of the points lie on {}, within {} mm of it",
                format!("{share:.0}"),
                name,
                short(rms)
            );
            Ok((out, said))
        });
    }

    pub(super) fn scans_mesh(&mut self) {
        let laid = self.scans.laid();
        let how = self.scans.make.unwrap_or_default();
        let name = match &laid[..] {
            [one] => one.name.clone(),
            _ => tr("Scan").into(),
        };
        self.run_task(tr("Mesh of the scans").into(), &[], move || {
            let t = std::time::Instant::now();
            let got = scans::surface(&laid, how);
            let took = t.elapsed();
            Box::new(move |app| match got {
                Ok(m) => {
                    let before = app.bodies.clone();
                    let n = m.triangles.len();
                    let id = app.add(Geometry::Mesh(Arc::new(m)), [0.0; 3]);
                    if let Some(b) = app.bodies.iter_mut().find(|b| b.id == id) {
                        b.name = name;
                    }
                    app.push_undo(before);
                    app.selected = Some(id);
                    app.scans.rows.iter_mut().for_each(|r| r.shown = false);
                    app.upload_pending = true;
                    app.status = tf!(
                        "A mesh of {} triangles in {}",
                        counted(n),
                        format!("{took:.1?}")
                    );
                    app.scans.said = tr("The mesh is made; the scans are hidden now.").into();
                }
                Err(e) => {
                    app.scans.said = tr_said(&e);
                    app.status = tr_said(&e);
                }
            })
        });
    }

    fn scans_compare(&mut self) {
        let Some(id) = self.scans_body() else {
            self.scans.said = tr("Select the body the scans are compared with").into();
            return;
        };
        self.selected = Some(id);
        let laid = self.scans.laid();
        self.deviation.name = match &laid[..] {
            [one] => one.name.clone(),
            _ => tr("Scan").into(),
        };
        self.deviation.points = scans::joined(laid.iter(), true).points;
        self.deviation.open = true;
        self.scans.open = false;
        self.upload_pending = true;
        self.deviation_compute();
    }

    /// A click while three places are asked for.
    pub(super) fn scans_click(&mut self, rect: Rect, at: Pos2) -> bool {
        let Some(mut pairs) = self.scans.pairs.take() else {
            return false;
        };
        let moved = pairs.from.len() == pairs.to.len();
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let mut best: Option<(f64, Vec3)> = None;
        for (k, r) in self.scans.rows.iter().enumerate().filter(|(_, r)| r.shown) {
            let own = pairs.which.is_none_or(|w| w == k);
            if own != moved {
                continue;
            }
            // (the nearest to the eye of those under the pointer)
            for p in &r.dots.mesh.vertices {
                let p = r.laid.place.point(*p);
                let Some(q) = self.camera.project(p, w, h) else {
                    continue;
                };
                let (x, y) = (
                    q[0] - (at.x - rect.left()) as f64,
                    q[1] - (at.y - rect.top()) as f64,
                );
                let off = (x * x + y * y).sqrt();
                if off > 7.0 {
                    continue;
                }
                let eye = (p - self.camera.eye()).length() * (1.0 + 2e-4 * off);
                if best.is_none_or(|b| eye < b.0) {
                    best = Some((eye, p));
                }
            }
        }
        if best.is_none() && !moved {
            let (o, dir) = self.view_ray(rect, at);
            best = pick_hit(&self.shown_bodies(), &self.cache, o, dir).map(|(_, p)| (0.0, p));
        }
        if let Some((_, p)) = best {
            match moved {
                true => pairs.from.push(p),
                false => pairs.to.push(p),
            }
        }
        match pairs.to.len() {
            3 => self.scans_paired(pairs),
            _ => self.scans.pairs = Some(pairs),
        }
        true
    }

    fn scans_paired(&mut self, pairs: Pairs) {
        let Some(place) = Place::of_pairs(&pairs.from, &pairs.to) else {
            self.scans.said = tr("The three places lie on one line: take others").into();
            return;
        };
        for (k, r) in self.scans.rows.iter_mut().enumerate() {
            if r.shown && pairs.which.is_none_or(|w| w == k) {
                r.laid.place = r.laid.place.then(&place);
            }
        }
        self.upload_pending = true;
        match pairs.which {
            None => self.scans_onto(true),
            Some(which) => self.scans_work("Scans laid over one another", move |all| {
                let others: Vec<Laid> = (all.iter().enumerate())
                    .filter(|(k, _)| *k != which)
                    .map(|(_, l)| l.clone())
                    .collect();
                let base = scans::joined(others.iter(), true);
                let own = scans::onto(&all[which..=which], &base, true)?;
                let mut out = all.to_vec();
                let fit = own.first().and_then(|l| l.fit);
                out.splice(which..=which, own);
                let (rms, share) = fit.map_or((0.0, 0.0), |f| (f.rms, 100.0 * f.share));
                let said = tf!(
                    "{}% of the points lie on {}, within {} mm of it",
                    format!("{share:.0}"),
                    tr("the other scans"),
                    short(rms)
                );
                Ok((out, said))
            }),
        }
    }

    /// The places clicked, numbered.
    pub(super) fn draw_scan_pairs(&self, ui: &egui::Ui, rect: Rect) {
        let Some(pairs) = self.scans.pairs.as_ref().filter(|_| self.scans.open) else {
            return;
        };
        let p = ui::palette(ui.ctx());
        let painter = ui.painter_at(rect);
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        for (all, fill) in [(&pairs.from, p.accent), (&pairs.to, p.warn)] {
            for (k, v) in all.iter().enumerate() {
                let Some(q) = self.camera.project(*v, w, h) else {
                    continue;
                };
                let at = Pos2::new(rect.left() + q[0] as f32, rect.top() + q[1] as f32);
                painter.circle(at, 9.0, fill, (1.5, Color32::WHITE));
                let font = egui::FontId::proportional(12.0);
                painter.text(at, egui::Align2::CENTER_CENTER, k + 1, font, Color32::WHITE);
            }
        }
    }

    /// The Scans window.
    pub(super) fn scans_ui(&mut self, ctx: &egui::Context) {
        if !self.scans.open {
            return;
        }
        let (mut open, mut anew) = (true, false);
        let mut ask = None;
        let body = self.scans_body();
        let body = body
            .and_then(|id| self.bodies.iter().find(|b| b.id == id))
            .map(|b| b.name.clone());
        let busy = self.work.busy();
        let s = &mut self.scans;
        ui::task_window(tr("Scans")).open(&mut open).show(ctx, |ui| {
            if s.rows.is_empty() {
                ui.label(tr("Points a scanner measured on a part (E57, PLY, PCD, PTX, XYZ and others): cleaned, laid over one another and onto a body, and made a mesh of."));
                ui.add_space(6.0);
            }
            anew = ui.add_enabled_ui(!busy, |ui| files_ui(ui, s, &mut ask)).inner;
            if s.rows.iter().any(|r| r.shown) {
                ui.add_enabled_ui(!busy, |ui| steps_ui(ui, s, body.as_deref(), &mut ask));
            }
            if !s.said.is_empty() {
                ui.add_space(6.0);
                ui.label(&s.said);
            }
        });
        self.upload_pending |= anew;
        if !open {
            self.scans.open = false;
            self.scans.pairs = None;
            self.upload_pending = true;
        }
        if let Some(ask) = ask {
            self.scans_do(ask);
        }
    }

    fn scans_do(&mut self, ask: Ask) {
        self.scans.said.clear();
        self.upload_pending = true;
        match ask {
            Ask::Open => {
                let files = rfd::FileDialog::new().add_filter(tr("Scan"), &scans::FILES);
                if let Some(paths) = files.pick_files() {
                    self.scans_open(paths);
                }
            }
            Ask::Undo => {
                if let Some(was) = self.scans.was.pop() {
                    self.scans.rows = was;
                    self.scans.pairs = None;
                }
            }
            Ask::Unit(u) => {
                self.scans.unit = Some(u);
                let next = self
                    .scans
                    .rows
                    .iter()
                    .map(|r| r.laid.in_unit(u.mm()))
                    .collect();
                let next = rows(next, &self.scans.rows, 0);
                self.scans.step(next);
                self.scans.make = None;
                self.scans.thin = None;
                self.fit_view();
            }
            Ask::Drop(k) => {
                let mut next = self.scans.rows.clone();
                next.remove(k);
                self.scans.step(next);
            }
            Ask::Turn(k) => {
                let mut next = self.scans.rows.clone();
                next[k].laid = next[k].laid.turned();
                next[k].dots = dots(&next[k].laid);
                self.scans.step(next);
            }
            Ask::Clean => self.scans_clean(),
            Ask::Thin => {
                let step = self.scans.thin.unwrap_or(0.0);
                self.scans_thin(step);
            }
            Ask::Gather => self.scans_gather(),
            Ask::OntoBody(near) => self.scans_onto(near),
            Ask::Pairs(which) => {
                let same = self.scans.pairs.as_ref().is_some_and(|p| p.which == which);
                self.scans.pairs = match same {
                    true => None,
                    false => Some(Pairs {
                        which,
                        ..Pairs::default()
                    }),
                }
            }
            Ask::Make => self.scans_mesh(),
            Ask::Compare => self.scans_compare(),
        }
    }

    /// For the demos: scans as they are, the window open.
    pub(super) fn scans_put(&mut self, all: Vec<Laid>) {
        self.scans.open = true;
        self.scans_take(rows(all, &[], 0), None);
    }
}

/// Whether something is to be drawn anew.
fn files_ui(ui: &mut egui::Ui, s: &mut ScansState, ask: &mut Option<Ask>) -> bool {
    let mut anew = false;
    ui.horizontal(|ui| {
        if ui.button(tr("Open scans…")).clicked() {
            *ask = Some(Ask::Open);
        }
        // (a file that tells its unit has none to be chosen)
        let now = s.rows.iter().find_map(|r| r.laid.unit);
        let now = now
            .and_then(|mm| Unit::ALL.iter().find(|u| u.0.mm() == mm))
            .map(|u| u.0);
        if now.is_some() || s.rows.is_empty() {
            let name = |u: Option<Unit>| {
                let of = u.and_then(|u| Unit::ALL.iter().find(|a| a.0 == u));
                of.map_or_else(|| tr("by size"), |u| u.1)
            };
            ui.label(tr("in"));
            ui::list(ui, "scan_unit", 90.0)
                .selected_text(name(now.or(s.unit)))
                .show_ui(ui, |ui| {
                    for (u, name) in Unit::ALL {
                        if ui
                            .selectable_label(now.or(s.unit) == Some(u), name)
                            .clicked()
                        {
                            *ask = Some(Ask::Unit(u));
                        }
                    }
                })
                .response
                .on_hover_text(tr("what the numbers in the files are"));
        }
        let undo = icons::button(ui, Icon::Undo, None, 20.0, false, !s.was.is_empty());
        if undo
            .on_hover_text(tr("the scans as they were a step before"))
            .clicked()
        {
            *ask = Some(Ask::Undo);
        }
    });
    ui.add_space(4.0);
    let many = s.rows.iter().filter(|r| r.shown).count();
    for (k, r) in s.rows.iter_mut().enumerate() {
        ui.horizontal(|ui| {
            let eye = if r.shown { Icon::Eye } else { Icon::EyeOff };
            if icons::button(ui, eye, None, 18.0, false, true).clicked() {
                r.shown = !r.shown;
                s.pairs = None;
                s.said.clear();
                anew = true;
            }
            anew |= ui.color_edit_button_rgb(&mut r.color).changed();
            ui.label(&r.laid.name);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let size = 18.0;
                let away = icons::button(ui, Icon::Trash, None, size, false, true);
                if away.on_hover_text(tr("Remove")).clicked() {
                    *ask = Some(Ask::Drop(k));
                }
                let on = s.pairs.as_ref().is_some_and(|p| p.which == Some(k));
                if many > 1 && r.shown {
                    let pairs = icons::button(ui, Icon::Mate, None, size, on, true);
                    if pairs
                        .on_hover_text(tr("Lay it over the other scans by three places"))
                        .clicked()
                    {
                        *ask = Some(Ask::Pairs(Some(k)));
                    }
                }
                let turn = icons::button(ui, Icon::Mirror, None, size, false, true);
                if turn.on_hover_text(tr("Turn it inside out")).clicked() {
                    *ask = Some(Ask::Turn(k));
                }
            });
        });
        let many = counted(r.laid.scan.points.len());
        let mut said = tf!("{} points, {} mm apart", many, short(r.laid.spacing));
        if let Some(f) = r.laid.fit {
            said += " · ";
            said += &tf!("lies within {} mm", short(f.rms));
        }
        ui.weak(said);
        if r.laid.fit.is_some_and(|f| f.either()) {
            let p = ui::palette(ui.ctx());
            ui.colored_label(p.warn, tr("it may lie another way too"))
                .on_hover_text(tr("The part looks the same from another side, or too little of it was seen to tell: look whether the scan lies right, or lay it on by three places."));
        }
    }
    anew
}

fn steps_ui(ui: &mut egui::Ui, s: &mut ScansState, body: Option<&str>, ask: &mut Option<Ask>) {
    let laid: Vec<&Laid> = s.rows.iter().filter(|r| r.shown).map(|r| &r.laid).collect();
    let many = laid.len();
    let points: f64 = laid.iter().map(|l| l.scan.points.len() as f64).sum();
    let mean: f64 = laid
        .iter()
        .map(|l| l.spacing * l.scan.points.len() as f64)
        .sum();
    let space = mean / points.max(1.0);
    if ui::section(ui, tr("Clean")) {
        ui.horizontal(|ui| {
            let b = ui.button(tr("Take stray points away"));
            if b.on_hover_text(tr(
                "points alone in the air, and small heaps apart from the part",
            ))
            .clicked()
            {
                *ask = Some(Ask::Clean);
            }
            let t = s.stray.get_or_insert(3.0);
            ui.add(
                egui::DragValue::new(t)
                    .speed(0.05)
                    .range(1.5..=20.0)
                    .suffix("×"),
            )
            .on_hover_text(tr(
                "how many times the usual distance a point may lie from its neighbours",
            ));
        });
        ui.horizontal(|ui| {
            let b = ui.button(tr("Fewer points"));
            if b.on_hover_text(tr(
                "one for each cube of this side: the mean of those in it",
            ))
            .clicked()
            {
                *ask = Some(Ask::Thin);
            }
            let t = s.thin.get_or_insert(2.0 * space);
            ui.add(
                egui::DragValue::new(t)
                    .speed(0.01 * space)
                    .range(1e-4..=1e4)
                    .max_decimals(3)
                    .suffix(" mm"),
            );
        });
    }
    if ui::section(ui, tr("Lay together")) {
        if many > 1 {
            let b = ui.button(tr("Lay the scans over one another"));
            if b.on_hover_text(tr(
                "each is found on the others by what they have in common; the first one stays",
            ))
            .clicked()
            {
                *ask = Some(Ask::Gather);
            }
        }
        let onto = body.map_or_else(
            || tr("Lay onto a body").to_string(),
            |b| tf!("Lay onto {}", b),
        );
        let b = ui.add_enabled(body.is_some(), egui::Button::new(onto));
        let b = b.on_disabled_hover_text(tr("select the body the scans were measured on"));
        if b.on_hover_text(tr("found by itself; all scans move as one"))
            .clicked()
        {
            *ask = Some(Ask::OntoBody(false));
        }
        let on = s.pairs.as_ref().is_some_and(|p| p.which.is_none());
        let b = egui::Button::new(tr("Lay by three places…")).selected(on);
        let b = ui.add_enabled(body.is_some(), b);
        let b = b.on_disabled_hover_text(tr("select the body the scans were measured on"));
        if b.on_hover_text(tr(
            "click three places on the scans, and the same ones on the body",
        ))
        .clicked()
        {
            *ask = Some(Ask::Pairs(None));
        }
        if let Some(p) = &s.pairs {
            let n = p.to.len() + 1;
            ui.strong(match p.from.len() == p.to.len() {
                true => tf!("Place {} of 3: click it on what moves", n),
                false => tf!("Place {} of 3: click the same one on what stays", n),
            });
        }
    }
    if ui::section(ui, tr("Mesh")) {
        let usual = 1.3 * space;
        let m = s.make.get_or_insert_default();
        ui::rows(ui, "scan_mesh", |ui| {
            ui::named(ui, tr("Detail"));
            let mut d = m.detail.unwrap_or(usual);
            let v = egui::DragValue::new(&mut d)
                .speed(0.01 * usual)
                .range(1e-4..=1e4);
            let v = ui.add(v.max_decimals(3).suffix(" mm"));
            if v.on_hover_text(tr("the smallest thing the mesh shows"))
                .changed()
            {
                m.detail = Some(d);
            }
            ui.end_row();
            ui::named(ui, tr("Smoothness"));
            ui.add(egui::Slider::new(&mut m.smooth, 0.0..=1.0).show_value(false))
                .on_hover_text(tr(
                    "left: through the points as they are; right: noise evened out",
                ));
            ui.end_row();
        });
        ui.checkbox(&mut m.open, tr("Leave open what was not seen"))
            .on_hover_text(tr("without this the mesh is closed everywhere"));
        ui.checkbox(&mut m.light, tr("Fewer triangles where it is flat"));
        ui.horizontal(|ui| {
            if ui.button(tr("Make the mesh")).clicked() {
                *ask = Some(Ask::Make);
            }
            let b = ui.add_enabled(
                body.is_some(),
                egui::Button::new(tr("Compare with the body")),
            );
            if b.on_hover_text(tr("each point colored by how far it lies from the body"))
                .clicked()
            {
                *ask = Some(Ask::Compare);
            }
        });
    }
}
