//! Create ▸ Hose: a hose from opening to opening, in the shape it takes by itself (see
//! `crate::hosing`). Openings and points are clicked in the view, points dragged there; the
//! hose is drawn while the window is open, without a solid being made.

use super::framing::Held;
use super::knobs::{Clicked, Knob, Knobs, Moved};
use super::NurbixApp;
use crate::derived::{Make, Source};
use crate::hosing::{stub, Grip, Hose, HoseEnd, Row, Stub};
use crate::i18n::{tf, tr, tr_said};
use crate::model::{refresh_cache, Geometry};
use crate::piping::{opening, Stop};
use eframe::egui::{self, Color32, Pos2, Rect, Shape, Stroke};
use nurbix_brep::hose::{self as laying, hose_size, nut_for, Tip, Want, SIZES};
use nurbix_brep::piping::Wrong;
use nurbix_brep::{EdgeRef, Part};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

type Shown = (Want, laying::Hose);

pub(super) struct HoseDialog {
    from: Vec<Held>,
    what: Hose,
    /// Which of its stops is chosen.
    stop: Option<usize>,
    edit: Option<u64>,
    tried: Option<(Hose, Vec<(Held, u64)>)>,
    parts: HashMap<usize, Part>,
    shown: Result<Shown, Wrong>,
    was: Option<Hose>,
    /// Whether the body it is open on gives way to what is drawn.
    hides: bool,
    knobs: Knobs,
}

fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

fn a3(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

/// The rows of a hose's measures; whether something was changed.
pub(super) fn size_rows(ui: &mut egui::Ui, salt: &str, h: &mut Hose) -> bool {
    let was = h.clone();
    let now = h.size();
    ui.label(tr("Hose"));
    let kinds = [("1SN", "1SN, one braid"), ("2SN", "2SN, two braids")];
    let kind = h.name.split(' ').next().unwrap_or("").to_string();
    let text = (kinds.iter().find(|k| k.0 == kind)).map_or("Own measures", |k| k.1);
    let mut to = None;
    crate::ui::list(ui, &format!("{salt}kind"), 190.0)
        .selected_text(tr(text))
        .show_ui(ui, |ui| {
            for (key, name) in kinds {
                if ui.selectable_label(kind == key, tr(name)).clicked() {
                    to = Some(key);
                }
            }
            let own = kind.is_empty();
            if ui.selectable_label(own, tr("Own measures")).clicked() {
                to = Some("");
            }
        });
    ui.end_row();
    match to {
        Some("") => h.name.clear(),
        Some(k) if k != kind => {
            let all = SIZES.iter().filter(|s| s.name.starts_with(k));
            let off = |s: &laying::HoseSize| (s.id - h.id).abs();
            if let Some(s) = all.min_by(|a, b| off(a).total_cmp(&off(b))) {
                h.take(s);
            }
        }
        _ => {}
    }
    match now {
        Some(s) => {
            ui.label(tr("Size"));
            let text = |s: &laying::HoseSize| format!("DN {}  {} × {}", s.dn, s.id, s.od);
            let list = crate::ui::list(ui, &format!("{salt}size"), 170.0).selected_text(text(s));
            let list = list.show_ui(ui, |ui| {
                for of in SIZES.iter().filter(|s| s.name.starts_with(&kind)) {
                    if ui.selectable_label(of.name == s.name, text(of)).clicked() {
                        h.take(of);
                    }
                }
            });
            let bar = format!("{} bar", s.bar);
            list.response.on_hover_text(tf!("Works at up to {}", bar));
            ui.end_row();
        }
        None => {
            let (id, od) = (h.id, h.od);
            super::bends::len_row(ui, "Inside diameter", &mut h.id, 0.5);
            super::bends::len_row(ui, "Outside diameter", &mut h.od, 1.0);
            if h.id != id {
                // (the wall stays)
                h.od = h.id + (od - id).max(0.2);
            }
        }
    }
    super::bends::len_row(ui, "Least radius", &mut h.radius, 1.0);
    *h != was
}

/// The row of how an end is held.
fn end_row(ui: &mut egui::Ui, name: &str, e: &mut HoseEnd, id: f64) {
    ui.label(tr(name));
    ui.horizontal(|ui| {
        crate::ui::list(ui, name, 170.0)
            .selected_text(tr(e.grip.name()))
            .show_ui(ui, |ui| {
                for g in Grip::ALL {
                    if g == Grip::Nut && nut_for(id).is_none() {
                        continue;
                    }
                    if ui.selectable_label(e.grip == g, tr(g.name())).clicked() && e.grip != g {
                        *e = HoseEnd::usual(g, id);
                    }
                }
            });
    });
    ui.end_row();
    let text = match e.grip {
        Grip::Plain => return,
        Grip::Pushed => "Pushed on by",
        Grip::Nut => "Fitting length",
    };
    super::bends::len_row(ui, text, &mut e.take, 1.0);
}

/// The parts of a hose in a list, with copies to take along.
pub(super) fn parts_ui(ui: &mut egui::Ui, rows: &[Row], files: bool) -> String {
    let rows: Vec<(usize, [String; 3])> = rows.iter().map(|r| (r.count, r.what.text())).collect();
    let mut said = String::new();
    super::pipes::list_ui(ui, "hose-parts", &rows);
    if files {
        ui.horizontal_wrapped(|ui| {
            super::pipes::list_files(ui, "hose-parts.csv", &rows, &mut said);
        });
    }
    said
}

impl NurbixApp {
    pub(super) fn open_hose(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let Some(size) = hose_size("2SN DN 12") else {
            return;
        };
        self.hose = Some(HoseDialog::new(Vec::new(), Hose::of(size), None));
    }

    /// Opens it again on the hose `id`.
    pub(super) fn open_hose_of(&mut self, id: u64) {
        let of = self.bodies.iter().find(|b| b.id == id).map(|b| &b.geom);
        if let Some(Geometry::Linked {
            from,
            make: Make::Hose(h),
        }) = of
        {
            let from = from.iter().map(|s| Held::of(s, &self.bodies)).collect();
            self.hose = Some(HoseDialog {
                was: Some((**h).clone()),
                ..HoseDialog::new(from, (**h).clone(), Some(id))
            });
        }
    }

    /// What the window asks for, as the geometry of a body.
    fn hose_geom(&self, d: &HoseDialog) -> Result<(Vec<Source>, Hose), String> {
        let to = self.loft_space(d.edit);
        let mut from: Vec<Source> = Vec::new();
        let mut what = d.what.clone();
        let mut now: HashMap<usize, usize> = HashMap::new();
        for k in what.sources_mut() {
            let at = match now.get(k) {
                Some(at) => *at,
                None => {
                    let h = (d.from.get(*k)).ok_or("the body of an opening is missing")?;
                    let at = self.loft_source(&mut from, h.body, &h.kept, d.edit, to)?;
                    let at = at.ok_or("the body of an opening is missing")?;
                    now.insert(*k, at);
                    at
                }
            };
            *k = at;
        }
        Ok((from, what))
    }

    /// Works out what is drawn, where something changed.
    fn try_hose(&self, d: &mut HoseDialog) {
        let rev = |h: &Held| {
            let b = self.bodies.iter().find(|b| Some(b.id) == h.body);
            (h.clone(), b.map_or(0, |b| b.rev))
        };
        let held: Vec<(Held, u64)> = d.from.iter().map(rev).collect();
        let same = |t: &(Hose, Vec<(Held, u64)>)| t.0 == d.what && t.1 == held;
        if d.tried.as_ref().is_some_and(same) {
            return;
        }
        if d.tried.as_ref().is_none_or(|t| t.1 != held) {
            d.parts = self.held_parts(&d.from, d.edit);
        }
        d.shown = d.what.lay(&d.parts);
        d.tried = Some((d.what.clone(), held));
    }

    pub(super) fn hose_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.hose.take() else {
            return;
        };
        self.try_hose(&mut d);
        let hides = d.shown.is_ok() && d.was.as_ref().is_some_and(|w| *w != d.what);
        self.upload_pending |= hides != d.hides;
        d.hides = hides;
        let (mut open, mut apply, mut cancel) = (true, false, false);
        let names: Vec<String> = (d.from.iter())
            .map(|h| {
                let b = self.bodies.iter().find(|b| Some(b.id) == h.body);
                b.map_or(tr("(deleted body)").to_string(), |b| b.name.clone())
            })
            .collect();
        crate::ui::task_window(tr("Hose"))
            .open(&mut open)
            .show(ctx, |ui| {
                let found = d.shown.as_ref().ok().map(|s| s.1.rod.length);
                crate::ui::rows(ui, "hose-size", |ui| {
                    size_rows(ui, "hose", &mut d.what);
                    let id = d.what.id;
                    let [a, b] = &mut d.what.ends;
                    end_row(ui, "Begins with", a, id);
                    end_row(ui, "Ends with", b, id);
                    super::bends::len_row(ui, "Straight at its ends", &mut d.what.straight, 0.0);
                    shape_rows(ui, &mut d.what, found);
                });
                ui.add_space(2.0);
                stops_ui(ui, &mut d, &names);
                told_ui(ui, &d);
                ui.horizontal_wrapped(|ui| {
                    let text = tr(if d.edit.is_some() { "Apply" } else { "Make" });
                    let can = d.shown.is_ok();
                    apply = ui.add_enabled(can, egui::Button::new(text)).clicked();
                    cancel = ui.button(tr("Cancel")).clicked();
                });
            });
        if (apply || cancel || !open) && d.hides {
            self.upload_pending = true;
        }
        if apply {
            self.when_built(move |app| app.apply_hose(d));
        } else if open && !cancel {
            self.hose = Some(d);
        }
    }

    fn apply_hose(&mut self, d: HoseDialog) {
        let (from, what) = match self.hose_geom(&d) {
            Ok(made) => made,
            Err(e) => {
                self.status = tr_said(&e);
                self.hose = Some(d);
                self.upload_pending = true;
                return;
            }
        };
        let reads: Vec<u64> = from.iter().filter_map(|s| s.body).collect();
        let name = tr("Hose");
        self.run_task(name.into(), &reads, move || {
            let made = what.made(&from);
            Box::new(move |app: &mut NurbixApp| match made {
                Ok(made) => {
                    let make = Make::Hose(Box::new(what));
                    app.take_made(Geometry::Linked { from, make }, d.edit, &[]);
                    if let (None, Some(id)) = (d.edit, app.selected) {
                        app.rename(id, format!("{name} {id}"));
                    }
                    let long = crate::units::length(made.laid.rod.length.round());
                    let round = crate::units::length(made.laid.rod.tightest().0.round());
                    app.status = tf!("Hose {} long, bent to a radius of {}", long, round);
                }
                Err(e) => {
                    app.status = format!("{name}: {}", tr_said(&e));
                    app.hose = Some(d);
                    app.upload_pending = true;
                }
            })
        });
    }

    /// A click in the view beside the stops there are: a new one.
    pub(super) fn hose_click(&mut self, rect: Rect, at: Pos2) -> bool {
        let Some(mut d) = self.hose.take() else {
            return false;
        };
        let to = self.loft_space(d.edit);
        let world = to.inverse();
        let goes_on = |s: &&Stop| d.what.stops.len() == 1 || matches!(s, Stop::At(_));
        let last = d.what.stops.last().filter(goes_on).and_then(|s| d.place(s));
        let last = last.map(|p| world.point(p));
        let clicked = self.clicked_place(rect, at, d.edit, 0.5 * d.what.od, last);
        match clicked {
            Some(Clicked::Rim(id, e, part)) => {
                let k = Held::hold(&mut d.from, id);
                let edge = EdgeRef::of(&part.transformed(&to), e);
                let n = d.put(Stop::Opening(k, edge));
                if n == 0 || n + 1 == d.what.stops.len() {
                    d.fit(n.min(1), stub(&part, e));
                }
            }
            Some(Clicked::Point(p)) => {
                d.put(Stop::At(a3(to.point(p))));
            }
            None => d.stop = None,
        }
        self.hose = Some(d);
        true
    }

    /// The stops in the world.
    fn hose_knobs(&self, d: &HoseDialog) -> (Vec<Knob>, Vec<usize>) {
        let world = self.loft_space(d.edit).inverse();
        let all = d.what.stops.iter().enumerate();
        all.filter_map(|(k, s)| {
            let knob = Knob {
                at: world.point(d.place(s)?),
                free: matches!(s, Stop::At(_)),
                own: true,
            };
            Some((knob, k))
        })
        .unzip()
    }

    /// The hose the window is open on, whose new shape is drawn in its place.
    pub(super) fn hose_anew(&self) -> Option<u64> {
        self.hose.as_ref().filter(|d| d.hides)?.edit
    }

    pub(super) fn hose_busy(&self) -> bool {
        self.hose.as_ref().is_some_and(|d| d.knobs.busy())
    }

    /// Drags the points; before the view takes the drag for itself.
    pub(super) fn hose_input(&mut self, ui: &egui::Ui, rect: Rect, resp: &egui::Response) {
        let Some(mut d) = self.hose.take() else {
            return;
        };
        let (knobs, of) = self.hose_knobs(&d);
        let chosen = of.iter().position(|k| Some(*k) == d.stop);
        match self.drag_knobs(&mut d.knobs, &knobs, chosen, ui, rect, resp) {
            Moved::Nothing => {}
            Moved::Chosen(k) => d.stop = Some(of[k]),
            Moved::To(k, p) => {
                let p = self.loft_space(d.edit).point(p);
                if let Some(Stop::At(q)) = d.what.stops.get_mut(of[k]) {
                    *q = a3(p);
                }
            }
        }
        self.hose = Some(d);
    }

    /// Draws the hose as it will be and its stops.
    pub(super) fn draw_hose(&self, ui: &egui::Ui, rect: Rect) {
        let Some(d) = &self.hose else { return };
        let world = self.loft_space(d.edit).inverse();
        let painter = ui.painter_at(rect);
        let pal = crate::ui::palette(ui.ctx());
        let on = |p: Vec3| self.on_screen(rect, world.point(p));
        let (knobs, of) = self.hose_knobs(d);
        match &d.shown {
            Ok((want, h)) => {
                let as_it_was = d.edit.is_some() && !d.hides;
                let faint = if as_it_was { 0.4 } else { 1.0 };
                let color = |by: f32| pal.accent.gamma_multiply(by * faint);
                let band = |line: &[Vec3], wide: f64, color: Color32| {
                    let line: Vec<Vec3> = line.iter().map(|p| world.point(*p)).collect();
                    self.draw_band(&painter, rect, &line, wide, color);
                };
                let rod = &h.rod;
                let mut line = vec![rod.along(h.own[0]).0];
                let mut s = 0.0;
                for w in rod.points.windows(2) {
                    s += (w[1] - w[0]).length();
                    if s > h.own[0] && s < h.own[1] {
                        line.push(w[1]);
                    }
                }
                line.push(rod.along(h.own[1]).0);
                band(&line, want.od, color(0.5));
                let n = rod.points.len() - 1;
                let ends = [
                    (rod.points[0], rod.ways[0]),
                    (rod.points[n], rod.ways[1] * -1.0),
                ];
                for (tip, (at, way)) in want.tips.iter().zip(ends) {
                    match *tip {
                        Tip::Plain => {}
                        Tip::Pushed { over } => {
                            let (a, b) = (0.5 * over - 5.0, 0.5 * over + 5.0);
                            let wide = want.od + 2.0;
                            band(&[at + way * a.max(0.0), at + way * b], wide, color(0.8));
                        }
                        Tip::Nut { take } => {
                            let Some(nut) = nut_for(want.id) else {
                                continue;
                            };
                            let high = 0.5 * nut.high;
                            band(&[at - way * high, at + way * high], nut.flats, color(0.8));
                            let to = take + 22.0 + 1.1 * want.id;
                            band(&[at + way * high, at + way * to], want.od + 4.0, color(0.7));
                        }
                    }
                }
                if !h.good {
                    if let Some(p) = on(rod.tightest().1) {
                        painter.circle_stroke(p, 12.0, Stroke::new(2.0_f32, pal.warn));
                    }
                }
            }
            Err(w) => {
                let pts: Vec<Pos2> = (d.what.stops.iter())
                    .filter_map(|s| d.place(s).and_then(on))
                    .collect();
                painter.add(Shape::line(pts, Stroke::new(1.5_f32, pal.text_faint)));
                if let Some(p) = on(w.at).filter(|_| !w.what.is_empty()) {
                    painter.circle_stroke(p, 12.0, Stroke::new(2.0_f32, pal.danger));
                }
            }
        }
        let chosen = of.iter().position(|k| Some(*k) == d.stop);
        self.draw_knobs(&d.knobs, &knobs, chosen, ui, rect);
    }

    /// Works out the parts of the hose `id` again where they are no longer remembered.
    pub(super) fn count_hose(&mut self, id: u64) {
        let of = self.bodies.iter().find(|b| b.id == id).map(|b| &b.geom);
        let Some(Geometry::Linked {
            from,
            make: Make::Hose(h),
        }) = of
        else {
            return;
        };
        let (from, h) = (from.clone(), h.clone());
        self.run_task(tr("Parts list").into(), &[id], move || {
            let made = h.made(&from).err();
            Box::new(move |app: &mut NurbixApp| {
                app.status = made.map_or(String::new(), |e| tr_said(&e));
            })
        });
    }
}

impl HoseDialog {
    fn new(from: Vec<Held>, what: Hose, edit: Option<u64>) -> HoseDialog {
        HoseDialog {
            from,
            what,
            stop: None,
            edit,
            tried: None,
            parts: HashMap::new(),
            shown: Err(Wrong {
                what: String::new(),
                at: Vec3::ZERO,
            }),
            was: None,
            hides: false,
            knobs: Knobs::default(),
        }
    }

    /// Where a stop lies in the space of the hose.
    fn place(&self, s: &Stop) -> Option<Vec3> {
        match s {
            Stop::At(p) | Stop::On(p) => Some(v3(*p)),
            Stop::Opening(k, e) => {
                let part = self.parts.get(k)?;
                opening(part, e.resolve(part)?).map(|o| o.at)
            }
        }
    }

    /// Puts a stop to it, at its end until it ends at an opening, then where it makes the line
    /// longer by the least; which it is then.
    fn put(&mut self, stop: Stop) -> usize {
        let stops = &self.what.stops;
        let n = stops.len();
        let closed = n > 1 && matches!(stops.last(), Some(Stop::Opening(..)));
        let k = match closed {
            false => n,
            true => {
                let at = |s: &Stop| self.place(s).unwrap_or(Vec3::ZERO);
                let all: Vec<Vec3> = stops.iter().map(at).collect();
                // (the body of a new opening is not at hand yet: its edge tells where it is)
                let p = match &stop {
                    Stop::Opening(_, e) => e.sig.map(|s| v3(s.0)),
                    s => self.place(s),
                };
                let more = |i: &usize| {
                    let (a, b, p) = (all[*i - 1], all[*i], p.unwrap_or(all[*i]));
                    (p - a).length() + (b - p).length() - (b - a).length()
                };
                let best = (1..n).min_by(|a, b| more(a).total_cmp(&more(b)));
                best.unwrap_or(n)
            }
        };
        self.what.stops.insert(k, stop);
        self.stop = Some(k);
        k
    }

    /// Holds the end `k` as the stub there asks for, and takes the size that goes with it where
    /// it is the first.
    fn fit(&mut self, k: usize, stub: Option<Stub>) {
        let Some(stub) = stub else { return };
        let h = &mut self.what;
        if h.stops.len() == 1 {
            h.fit(&stub);
        }
        if let Some(grip) = h.grip_on(&stub) {
            h.ends[k] = HoseEnd::usual(grip, h.id);
        }
    }
}

/// The rows of its length and of its weight; `found` is how long it is now.
fn shape_rows(ui: &mut egui::Ui, h: &mut Hose, found: Option<f64>) {
    ui.label(tr("Length"));
    ui.horizontal(|ui| {
        let own = h.length.is_some();
        let tip = tr("The shortest hose that is nowhere bent tighter than its least radius");
        if (ui.selectable_label(!own, tr("shortest")).on_hover_text(tip)).clicked() {
            h.length = None;
        }
        let tip = tr("From end to end, with its fittings");
        if (ui.selectable_label(own, tr("given")).on_hover_text(tip)).clicked() && !own {
            h.length = Some(found.unwrap_or(500.0).ceil());
        }
    });
    ui.end_row();
    if let Some(l) = &mut h.length {
        ui.label("");
        ui.add(crate::units::len(l).speed(1.0).range(1.0..=1e6));
        ui.end_row();
    }
    ui.label(tr("Weight"));
    ui.horizontal(|ui| {
        let mut hangs = h.droop.is_some();
        if ui.checkbox(&mut hangs, tr("hangs")).changed() {
            h.droop = hangs.then_some(150.0);
        }
        if let Some(d) = &mut h.droop {
            let tip = tr("How far the free end of a metre of this hose droops when its other end is held level: that tells how its weight goes with its stiffness");
            ui.add(crate::units::len(d).speed(1.0).range(0.1..=950.0))
                .on_hover_text(tip);
        }
    });
    ui.end_row();
}

/// What is known of the hose drawn.
fn told_ui(ui: &mut egui::Ui, d: &HoseDialog) {
    let pal = crate::ui::palette(ui.ctx());
    match &d.shown {
        Ok((_, h)) => {
            let n = |v: f64| crate::units::length((10.0 * v).round() / 10.0);
            let (round, _) = h.rod.tightest();
            ui.label(tf!(
                "{} from end to end, cut to {}",
                n(h.rod.length),
                n(h.cut())
            ));
            match h.good {
                true => ui.weak(tf!("Tightest bend: radius {}", n(round))),
                false => ui.colored_label(
                    pal.warn,
                    tf!(
                        "Bent to a radius of {}, tighter than the {} it allows.",
                        n(round),
                        n(d.what.radius)
                    ),
                ),
            };
            if h.loops(d.what.radius) {
                let text = "It has to go round in loops to keep its radius: move its points, or lead it another way.";
                ui.colored_label(pal.warn, tr(text));
            }
            egui::CollapsingHeader::new(tr("Parts list"))
                .id_salt("hose-list")
                .show(ui, |ui| parts_ui(ui, &d.what.rows(h), false));
        }
        Err(w) if !w.what.is_empty() => {
            ui.colored_label(pal.danger, tr_said(&w.what));
        }
        Err(_) => {}
    }
}

fn stops_ui(ui: &mut egui::Ui, d: &mut HoseDialog, names: &[String]) {
    let mut out = None;
    for (k, s) in d.what.stops.iter_mut().enumerate() {
        ui.horizontal(|ui| {
            let picked = d.stop == Some(k);
            let text = match s {
                Stop::Opening(b, _) => {
                    let name = names.get(*b).map_or("", |n| n.as_str());
                    tf!("{}: opening of {}", k + 1, name)
                }
                _ => format!("{}:", k + 1),
            };
            let button = egui::Button::selectable(picked, text).truncate();
            if ui.add(button).clicked() {
                d.stop = (!picked).then_some(k);
            }
            if let Stop::At(p) = s {
                for v in p {
                    ui.add(crate::units::len(v).speed(1.0));
                }
            }
            if ui.small_button("×").on_hover_text(tr("Take out")).clicked() {
                out = Some(k);
            }
        });
    }
    if let Some(k) = out {
        d.what.stops.remove(k);
        d.stop = None;
    }
    ui.weak(match d.what.stops.len() {
        0 => tr("Click what the hose begins at: the rim of a pipe, a thread or a hole."),
        1 => tr("Click where it ends, or a point it goes through."),
        _ => tr("Click points or round clips for it to go through, and drag the points."),
    });
}
