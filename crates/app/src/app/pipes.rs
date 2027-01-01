//! Create ▸ Pipes: runs of pipe between the openings of bodies, with their elbows, tees,
//! reducers and flanges (see `crate::piping`). Openings, points and places on the run are
//! clicked in the view, points dragged there; what will be made is drawn while the window is
//! open, without a solid being made.

use super::framing::Held;
use super::mover::{along, on_plane, round_step, segment_distance};
use super::NurbixApp;
use crate::derived::{Make, Source};
use crate::frames::Along;
use crate::i18n::{tf, tr, tr_said};
use crate::model::{pick_snap, refresh_cache, Geometry};
use crate::piping::{
    bends_csv, flange_at, list_csv, mouth, nearest, opening, openings, size_for, Corner, Course,
    End, Line, PipeSize, Pipes, Row, Stop,
};
use eframe::egui::{self, Color32, PointerButton, Pos2, Rect, Shape, Stroke, Vec2};
use nurbix_brep::piping::route::{square, Stop as Place, Want};
use nurbix_brep::piping::sizes::{self, Series};
use nurbix_brep::piping::{lay, Bit, Kind, Laid, Leg, Wrong};
use nurbix_brep::{EdgeRef, Part};
use nurbix_mesh::tree::Tree;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

/// How long the arrows at a chosen point are, in points of the screen.
const ARM: f64 = 64.0;
const GOLD: Color32 = Color32::from_rgb(255, 176, 40);

/// What lies under the pointer.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Hot {
    /// A stop of a line.
    Stop(usize, usize),
    /// The arrow along x, y or z at the chosen one.
    Arrow(usize),
}

/// A point being dragged.
struct Grab {
    hot: Hot,
    centre: Vec3,
    way: Vec3,
    from: Vec3,
}

/// What is drawn of a run that is not made yet, in the world.
struct Shown {
    laid: Laid,
    /// The lines worked out, in the space of the run, and which line each is.
    legs: Vec<Leg>,
    of: Vec<usize>,
    rows: Vec<Row>,
    /// The outside diameters of the sizes.
    wide: Vec<f64>,
    /// How much pipe it takes.
    long: f64,
}

pub(super) struct PipesDialog {
    from: Vec<Held>,
    pub(super) what: Pipes,
    /// The line shown, and which of its stops is chosen.
    pub(super) at: usize,
    stop: Option<usize>,
    edit: Option<u64>,
    tried: Option<(Pipes, Vec<(Held, u64)>)>,
    parts: HashMap<usize, Part>,
    shown: Result<Shown, Wrong>,
    /// What came of looking for a way round the bodies.
    said: Option<String>,
    /// The run as it was when the window was opened on it.
    was: Option<Pipes>,
    /// Whether the body it is open on gives way to what is drawn.
    hides: bool,
    /// The points that search put there: the next one begins without them.
    found: Vec<[f64; 3]>,
    hot: Option<Hot>,
    grab: Option<Grab>,
}

fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

fn a3(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn axis(k: usize) -> Vec3 {
    let on = |i: usize| f64::from(u8::from(i == k));
    Vec3::new(on(0), on(1), on(2))
}

impl PipesDialog {
    fn new(from: Vec<Held>, what: Pipes, edit: Option<u64>) -> PipesDialog {
        PipesDialog {
            from,
            what,
            at: 0,
            stop: None,
            edit,
            tried: None,
            parts: HashMap::new(),
            shown: Err(Wrong {
                what: String::new(),
                at: Vec3::ZERO,
            }),
            said: None,
            was: None,
            hides: false,
            found: Vec::new(),
            hot: None,
            grab: None,
        }
    }

    fn line(&mut self) -> &mut Line {
        self.at = self.at.min(self.what.lines.len() - 1);
        &mut self.what.lines[self.at]
    }

    /// Gives the line `k` a size; one no line has any more goes.
    fn give(&mut self, k: usize, size: PipeSize) {
        let old = self.what.sizes.iter().position(|s| *s == size);
        self.what.lines[k].size = old.unwrap_or_else(|| {
            self.what.sizes.push(size);
            self.what.sizes.len() - 1
        });
        let mut i = 0;
        while i < self.what.sizes.len() {
            if self.what.lines.iter().any(|l| l.size == i) {
                i += 1;
                continue;
            }
            self.what.sizes.remove(i);
            for l in self.what.lines.iter_mut().filter(|l| l.size > i) {
                l.size -= 1;
            }
        }
    }

    /// Another line like the one shown, without its stops.
    fn another(&mut self) {
        let l = self.line();
        let square = match &l.course {
            Course::Through { square, .. } => *square,
            Course::Lines(_) => true,
        };
        let new = Line {
            course: Course::Through {
                stops: Vec::new(),
                square,
            },
            size: l.size,
            ends: [End::Plain; 2],
        };
        self.what.lines.push(new);
        self.at = self.what.lines.len() - 1;
        self.stop = None;
    }

    /// Where a stop lies in the space of the run.
    fn place(&self, line: usize, s: &Stop) -> Option<Vec3> {
        match s {
            Stop::At(p) => Some(v3(*p)),
            Stop::Opening(k, e) => {
                let part = self.parts.get(k)?;
                opening(part, e.resolve(part)?).map(|o| o.at)
            }
            Stop::On(p) => {
                let Ok(s) = &self.shown else {
                    return Some(v3(*p));
                };
                let before = s.of.iter().take_while(|l| **l < line).count();
                nearest(&s.legs[..before], v3(*p)).map(|n| n.0)
            }
        }
    }

    /// Puts a stop to the line shown: an opening or a place on another line ends it, a point
    /// goes where it makes the line longer by the least. A line with both its ends gives way to
    /// a new one where another end is put.
    fn put(&mut self, stop: Stop) {
        let ends = |s: Option<&Stop>| matches!(s, Some(Stop::Opening(..) | Stop::On(_)));
        let is_end = ends(Some(&stop));
        let full = match &self.line().course {
            Course::Through { stops, .. } => {
                stops.len() > 1 && (ends(stops.last()) || (is_end && ends(stops.first())))
            }
            Course::Lines(_) => true,
        };
        let closed = match &self.line().course {
            Course::Through { stops, .. } => stops.len() > 1 && ends(stops.last()),
            Course::Lines(_) => true,
        };
        if is_end && full && closed {
            self.another();
        }
        let at = self.at;
        let places: Vec<Vec3> = match &self.what.lines[at].course {
            Course::Through { stops, .. } => {
                let all = stops.iter().map(|s| self.place(at, s));
                all.map(|p| p.unwrap_or(Vec3::ZERO)).collect()
            }
            Course::Lines(_) => Vec::new(),
        };
        let p = match &stop {
            Stop::At(p) => v3(*p),
            _ => Vec3::ZERO,
        };
        let Course::Through { stops, .. } = &mut self.what.lines[at].course else {
            return;
        };
        let k = match (is_end, stops.len()) {
            (true, n) | (_, n @ 0..=1) => n,
            (false, n) if !closed => n,
            (false, n) => {
                let more = |i: &usize| {
                    let (a, b) = (places[*i - 1], places[*i]);
                    (p - a).length() + (b - p).length() - (b - a).length()
                };
                let best = (1..n).min_by(|a, b| more(a).total_cmp(&more(b)));
                best.unwrap_or(n)
            }
        };
        stops.insert(k, stop);
        self.stop = Some(k);
    }
}

/// The rows of a size of pipe; whether something was changed.
pub(super) fn size_rows(ui: &mut egui::Ui, salt: impl std::fmt::Debug, s: &mut PipeSize) -> bool {
    let was = s.clone();
    let now = s.size();
    let series = now.map(|n| n.series);
    ui.label(tr("Pipe"));
    let text = series.map_or(tr("Own measures"), |s| tr(s.name()));
    let mut to = None;
    crate::ui::list(ui, &format!("{salt:?}series"), 190.0)
        .selected_text(text)
        .show_ui(ui, |ui| {
            for of in Series::ALL {
                if ui
                    .selectable_label(series == Some(of), tr(of.name()))
                    .clicked()
                {
                    to = Some(Some(of));
                }
            }
            if ui
                .selectable_label(series.is_none(), tr("Own measures"))
                .clicked()
            {
                to = Some(None);
            }
        });
    ui.end_row();
    match to {
        Some(Some(of)) if series != Some(of) => *s = PipeSize::of(&size_for(of, s.od)),
        Some(None) => {
            s.name.clear();
            s.class.clear();
            if s.corner == Corner::Short {
                s.corner = Corner::Long;
            }
        }
        _ => {}
    }
    match now {
        Some(n) => {
            ui.label(tr("Size"));
            crate::ui::list(ui, &format!("{salt:?}size"), 150.0)
                .selected_text(format!("{}  Ø{}", n.name, n.od))
                .show_ui(ui, |ui| {
                    for of in n.series.sizes() {
                        let text = format!("{}  Ø{}", of.name, of.od);
                        if ui.selectable_label(of.at == n.at, text).clicked() && of.at != n.at {
                            let (corner, class) = (s.corner, s.class.clone());
                            let radius = s.radius / s.od * of.od;
                            *s = PipeSize::of(&of);
                            (s.corner, s.class, s.radius) = (corner, class, radius.round());
                        }
                    }
                });
        }
        None => {
            ui.label(tr("Outside diameter"));
            ui.add(crate::units::len(&mut s.od).speed(0.1).range(0.1..=5000.0));
        }
    }
    ui.end_row();
    ui.label(tr("Wall thickness"));
    ui.horizontal(|ui| {
        let most = 0.49 * s.od;
        ui.add(
            crate::units::len(&mut s.wall)
                .speed(0.02)
                .range(0.01..=most),
        );
        if let Some(n) = now {
            for (name, w) in n.walls.iter().enumerate().filter_map(|(i, w)| {
                let again = n.walls[..i].iter().any(|v| v.1 == w.1);
                (!again).then_some(w)
            }) {
                let text = match name.is_empty() {
                    true => crate::expr::show(*w),
                    false => name.to_string(),
                };
                let on = (s.wall - w).abs() < 1e-9;
                if n.walls[1].1 != n.walls[0].1 && ui.selectable_label(on, text).clicked() {
                    s.wall = *w;
                }
            }
        }
    });
    ui.end_row();
    ui.label(tr("Corners"));
    crate::ui::list(ui, &format!("{salt:?}corner"), 150.0)
        .selected_text(tr(s.corner.name()))
        .show_ui(ui, |ui| {
            for c in Corner::ALL {
                let can = match (c, now) {
                    (Corner::Short, Some(n)) => n.elbow(true).is_some(),
                    (Corner::Long, Some(n)) => n.elbow(false).is_some(),
                    (Corner::Short, None) => false,
                    _ => true,
                };
                if can {
                    ui.selectable_value(&mut s.corner, c, tr(c.name()));
                }
            }
        });
    ui.end_row();
    if s.corner == Corner::Bent || now.is_none() {
        ui.label(tr("Bend radius"));
        let least = 0.51 * s.od;
        ui.add(
            crate::units::len(&mut s.radius)
                .speed(0.2)
                .range(least..=1e5),
        );
        ui.end_row();
    }
    if let Some(n) = now.filter(|n| n.series.classes().len() > 1) {
        ui.label(tr("Flanges"));
        ui.horizontal(|ui| {
            for c in n.series.classes() {
                if ui.selectable_label(s.class == *c, *c).clicked() {
                    s.class = c.to_string();
                }
            }
        });
        ui.end_row();
    }
    *s != was
}

/// The parts of a run in a list, with copies to take along; what was done is said.
pub(super) fn parts_ui(ui: &mut egui::Ui, rows: &[Row], sizes: &[PipeSize], files: bool) -> String {
    let mut said = String::new();
    egui::Grid::new("pipe-parts")
        .num_columns(2)
        .min_col_width(0.0)
        .spacing([10.0, 4.0])
        .show(ui, |ui| {
            for r in rows {
                ui.label(format!("{} ×", r.count));
                let [what, size, sheet] = r.what.text(sizes);
                let text = ui.add(egui::Label::new(format!("{what}  {size}")).wrap());
                if !sheet.is_empty() {
                    text.on_hover_text(sheet);
                }
                ui.end_row();
            }
        });
    if !files {
        return said;
    }
    let bent = rows
        .iter()
        .any(|r| matches!(&r.what, crate::piping::What::Pipe { bends, .. } if !bends.is_empty()));
    let mut save = |name: &str, text: String| {
        let ask = rfd::FileDialog::new()
            .add_filter("CSV", &["csv"])
            .set_file_name(name);
        if let Some(path) = ask.save_file() {
            said = match std::fs::write(&path, text) {
                Ok(()) => tf!("Wrote {}", path.display()),
                Err(e) => tf!("Could not write {}: {}", path.display(), e),
            };
        }
    };
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Copy")).clicked() {
            ui.ctx().copy_text(list_csv(rows, sizes));
        }
        if ui.button(tr("Export CSV…")).clicked() {
            save("pipe-parts.csv", list_csv(rows, sizes));
        }
        let tip =
            tr("For a tube bender: how far the tube is pushed on, turned and bent for each bend");
        if bent && ui.button(tr("Bend table…")).on_hover_text(tip).clicked() {
            save("bend-table.csv", bends_csv(rows, sizes));
        }
    });
    said
}

impl NurbixApp {
    /// Opens the window; on the lines picked, where there are some.
    pub(super) fn open_pipes(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let first = sizes::size("DN 50").map(|s| PipeSize::of(&s));
        let Some(size) = first else { return };
        let mut d = PipesDialog::new(Vec::new(), Pipes::new(size), None);
        let wires: Vec<u64> = (self.picked_bodies().into_iter())
            .filter(|id| {
                let part = self.cache.get(*id).and_then(|c| c.part.as_ref());
                part.is_some_and(|p| p.is_wire())
            })
            .collect();
        if !wires.is_empty() {
            let size = d.what.lines[0].size;
            d.what.lines = (wires.into_iter())
                .map(|id| Line {
                    course: Course::Lines(Along::All(Held::hold(&mut d.from, id))),
                    size,
                    ends: [End::Plain; 2],
                })
                .collect();
        }
        self.pipes = Some(d);
    }

    /// Opens it again on the run `id`.
    pub(super) fn open_pipes_of(&mut self, id: u64) {
        let of = self.bodies.iter().find(|b| b.id == id).map(|b| &b.geom);
        if let Some(Geometry::Linked {
            from,
            make: Make::Pipes(p),
        }) = of
        {
            let from = from.iter().map(|s| Held::of(s, &self.bodies)).collect();
            self.pipes = Some(PipesDialog {
                was: Some((**p).clone()),
                ..PipesDialog::new(from, (**p).clone(), Some(id))
            });
        }
    }

    /// What the window asks for, as the geometry of a body.
    fn pipes_geom(&self, d: &PipesDialog) -> Result<(Vec<Source>, Pipes), String> {
        let to = self.loft_space(d.edit);
        let mut from: Vec<Source> = Vec::new();
        let mut what = d.what.clone();
        let some = |l: &Line| match &l.course {
            Course::Through { stops, .. } => stops.len() > 1,
            Course::Lines(_) => true,
        };
        what.lines.retain(some);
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
    fn try_pipes(&self, d: &mut PipesDialog) {
        let rev = |h: &Held| {
            let b = self.bodies.iter().find(|b| Some(b.id) == h.body);
            (h.clone(), b.map_or(0, |b| b.rev))
        };
        let held: Vec<(Held, u64)> = d.from.iter().map(rev).collect();
        let same = |t: &(Pipes, Vec<(Held, u64)>)| t.0 == d.what && t.1 == held;
        if d.tried.as_ref().is_some_and(same) {
            return;
        }
        let to = self.loft_space(d.edit);
        if d.tried.as_ref().is_none_or(|t| t.1 != held) {
            d.parts.clear();
            for (k, h) in d.from.iter().enumerate() {
                let part = match (h.body, &h.kept) {
                    (Some(id), _) => self.world_part(id).map(|p| p.transformed(&to)),
                    (None, Some(s)) => s.part().ok(),
                    _ => None,
                };
                d.parts.extend(part.map(|p| (k, p)));
            }
        }
        d.shown = d.what.ready_of(&d.parts).and_then(|r| {
            if r.legs.is_empty() {
                return Err(Wrong {
                    what: String::new(),
                    at: Vec3::ZERO,
                });
            }
            let laid = lay(&r.legs, &r.specs, &r.how)?;
            let rows = d.what.rows(&laid);
            let of_pipe = rows.iter().map(|r| match &r.what {
                crate::piping::What::Pipe { long, .. } => r.count as f64 * long,
                _ => 0.0,
            });
            Ok(Shown {
                long: of_pipe.sum(),
                rows,
                laid,
                legs: r.legs,
                of: r.of,
                wide: r.specs.iter().map(|s| s.od).collect(),
            })
        });
        d.tried = Some((d.what.clone(), held));
    }

    pub(super) fn pipes_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.pipes.take() else {
            return;
        };
        self.try_pipes(&mut d);
        let hides = d.shown.is_ok() && d.was.as_ref().is_some_and(|w| *w != d.what);
        self.upload_pending |= hides != d.hides;
        d.hides = hides;
        d.at = d.at.min(d.what.lines.len() - 1);
        let (mut open, mut apply, mut cancel, mut round) = (true, false, false, false);
        let names: Vec<String> = (d.from.iter())
            .map(|h| {
                let b = self.bodies.iter().find(|b| Some(b.id) == h.body);
                b.map_or(tr("(deleted body)").to_string(), |b| b.name.clone())
            })
            .collect();
        crate::ui::task_window(tr("Pipes")).open(&mut open).show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                for k in 0..d.what.lines.len() {
                    let size = d.what.sizes.get(d.what.lines[k].size);
                    let size = size.map_or(String::new(), |s| match s.size() {
                        Some(n) => n.name.to_string(),
                        None => format!("Ø{}", crate::expr::show(s.od)),
                    });
                    if ui.selectable_label(d.at == k, format!("{}. {size}", k + 1)).clicked() {
                        (d.at, d.stop) = (k, None);
                    }
                }
                let tip = tr("Another line: from an opening, or from a place on this run where it branches off");
                if ui.button("+").on_hover_text(tip).clicked() {
                    d.another();
                }
                if d.what.lines.len() > 1 && ui.button(tr("Delete")).clicked() {
                    let at = d.at;
                    d.what.lines.remove(at);
                    d.at = at.min(d.what.lines.len() - 1);
                    d.stop = None;
                    let size = d.what.sizes[d.what.lines[0].size].clone();
                    d.give(0, size);
                }
            });
            ui.add_space(2.0);
            let at = d.at;
            let mut size = d.what.sizes[d.what.lines[at].size].clone();
            crate::ui::rows(ui, "pipe-size", |ui| {
                if size_rows(ui, "pipe", &mut size) {
                    d.give(at, size);
                }
                let spec = d.what.sizes[d.what.lines[at].size].size();
                let flanged = spec.is_some_and(|s| !s.series.classes().is_empty());
                let line = &mut d.what.lines[at];
                for (k, name) in ["Begins with", "Ends with"].into_iter().enumerate() {
                    ui.label(tr(name));
                    crate::ui::list(ui, name, 150.0)
                        .selected_text(tr(line.ends[k].name()))
                        .show_ui(ui, |ui| {
                            let all = End::ALL.into_iter().filter(|e| flanged || *e == End::Plain);
                            for e in all {
                                ui.selectable_value(&mut line.ends[k], e, tr(e.name()));
                            }
                        });
                    ui.end_row();
                    if !flanged {
                        line.ends[k] = End::Plain;
                    }
                }
                if let Course::Through { square, .. } = &mut line.course {
                    ui.label(tr("Runs"));
                    ui.horizontal(|ui| {
                        ui.selectable_value(square, true, tr("along the axes"));
                        ui.selectable_value(square, false, tr("straight"));
                    });
                    ui.end_row();
                }
            });
            ui.add_space(2.0);
            round = stops_ui(ui, &mut d, &names);
            crate::ui::rows(ui, "pipe-how", |ui| {
                super::bends::len_row(ui, "Straight from openings", &mut d.what.lead, 0.0);
                super::bends::len_row(ui, "Gap at the welds", &mut d.what.gap, 0.0);
                super::bends::len_row(ui, "Gasket thickness", &mut d.what.gasket, 0.0);
                ui.label(tr("Branches"));
                let text = |welded: bool| tr(if welded { "welded on" } else { "by tees" });
                crate::ui::list(ui, "pipe-branches", 120.0)
                    .selected_text(text(d.what.welded))
                    .show_ui(ui, |ui| {
                        for w in [false, true] {
                            ui.selectable_value(&mut d.what.welded, w, text(w));
                        }
                    });
                ui.end_row();
            });
            let pal = crate::ui::palette(ui.ctx());
            match &d.shown {
                Ok(s) => {
                    let long = crate::units::length(s.long.round());
                    let text = match s.laid.pieces.len() {
                        1 => tf!("1 part, {} of pipe", long),
                        n => tf!("{} parts, {} of pipe", n, long),
                    };
                    egui::CollapsingHeader::new(text)
                        .id_salt("pipe-list")
                        .show(ui, |ui| parts_ui(ui, &s.rows, &d.what.sizes, false));
                    if !s.laid.clashes.is_empty() {
                        let n = s.laid.clashes.len();
                        let text = tf!("Pipes run through each other at {} places.", n);
                        ui.colored_label(pal.warn, text);
                    }
                }
                Err(w) if !w.what.is_empty() => {
                    ui.colored_label(pal.danger, tr_said(&w.what));
                }
                Err(_) => {}
            }
            if let Some(said) = &d.said {
                ui.weak(tr_said(said));
            }
            ui.horizontal_wrapped(|ui| {
                let text = tr(if d.edit.is_some() { "Apply" } else { "Make" });
                apply = ui.add_enabled(d.shown.is_ok(), egui::Button::new(text)).clicked();
                cancel = ui.button(tr("Cancel")).clicked();
            });
        });
        if round {
            d.said = Some(self.round_bodies(&mut d));
        }
        if (apply || cancel || !open) && d.hides {
            self.upload_pending = true;
        }
        if apply {
            self.when_built(move |app| app.apply_pipes(d));
        } else if open && !cancel {
            self.pipes = Some(d);
        }
    }

    pub(super) fn apply_pipes(&mut self, d: PipesDialog) {
        let (from, what) = match self.pipes_geom(&d) {
            Ok(made) => made,
            Err(e) => {
                self.status = tr_said(&e);
                self.pipes = Some(d);
                self.upload_pending = true;
                return;
            }
        };
        let reads: Vec<u64> = from.iter().filter_map(|s| s.body).collect();
        let name = tr("Pipe run");
        self.run_task(name.into(), &reads, move || {
            let made = what.made(&from);
            Box::new(move |app: &mut NurbixApp| match made {
                Ok(made) => {
                    let curves: Vec<u64> = (from.iter().filter_map(|s| s.body))
                        .filter(|id| {
                            let part = app.cache.get(*id).and_then(|c| c.part.as_ref());
                            part.is_some_and(|p| p.is_wire())
                        })
                        .collect();
                    let long: f64 = made.lengths().iter().map(|l| l.1).sum();
                    let make = Make::Pipes(Box::new(what));
                    app.take_made(Geometry::Linked { from, make }, d.edit, &[]);
                    // (the lines have done their work)
                    for b in app.bodies.iter_mut().filter(|b| curves.contains(&b.id)) {
                        b.visible = false;
                    }
                    if let (None, Some(id)) = (d.edit, app.selected) {
                        app.rename(id, format!("{name} {id}"));
                    }
                    app.status = tf!(
                        "Pipe run of {} pieces, {} of pipe",
                        made.laid.pieces.len(),
                        crate::units::length(long.round())
                    );
                }
                Err(e) => {
                    app.status = format!("{name}: {}", tr_said(&e));
                    app.pipes = Some(d);
                    app.upload_pending = true;
                }
            })
        });
    }

    /// A click in the view beside the stops there are: a new one.
    pub(super) fn pipes_click(&mut self, rect: Rect, at: Pos2) -> bool {
        let Some(mut d) = self.pipes.take() else {
            return false;
        };
        d.said = None;
        match self.pipe_stop(&mut d, rect, at) {
            Some(stop) => d.put(stop),
            None => d.stop = None,
        }
        self.pipes = Some(d);
        true
    }

    /// The stop a click asks for: a place on a line of the run, an opening, a corner of curves,
    /// or a point in front of a face as far as the pipe is thick.
    fn pipe_stop(&self, d: &mut PipesDialog, rect: Rect, at: Pos2) -> Option<Stop> {
        let to = self.loft_space(d.edit);
        let world = to.inverse();
        let screen = |p: Vec3| self.on_screen(rect, world.point(p));
        let line = d.at;
        let empty =
            matches!(&d.what.lines[line].course, Course::Through { stops, .. } if stops.is_empty());
        if let Ok(s) = &d.shown {
            // (only a line before it: the ones after may hang on it)
            let mut best: Option<(f32, Vec3)> = None;
            for (leg, of) in s.legs.iter().zip(&s.of) {
                if *of == line || (*of > line && !empty) {
                    continue;
                }
                for w in leg.path.windows(2) {
                    let (Some(a), Some(b)) = (screen(w[0]), screen(w[1])) else {
                        continue;
                    };
                    let off = segment_distance(at, a, b);
                    if off < 9.0 && best.is_none_or(|b| off < b.0) {
                        let t = ((at - a).dot(b - a) / (b - a).length_sq().max(1e-6)) as f64;
                        best = Some((off, w[0] + (w[1] - w[0]) * t.clamp(0.0, 1.0)));
                    }
                }
            }
            if let Some((_, p)) = best {
                return Some(Stop::On(a3(p)));
            }
        }
        let own = |id: u64| Some(id) != d.edit;
        let rim = self
            .edge_at(rect, at)
            .filter(|e| own(e.0))
            .and_then(|(id, e)| {
                let part = self.world_part(id)?;
                mouth(&part, e).map(|e| (id, e, part))
            });
        let (o, dir) = self.view_ray(rect, at);
        let hit = crate::model::pick_face(&self.shown_bodies(), &self.cache, o, dir);
        let hit = hit.filter(|h| own(h.0));
        // (a click on the flat face beside a hole means the hole nearest to it)
        let rim = rim.or_else(|| {
            let (id, face, p) = hit?;
            let part = self.world_part(id)?;
            let round = openings(&part, face).into_iter().filter_map(|(k, o)| {
                let off = ((p - o.at).length() - 0.5 * o.d).abs();
                (off < 0.5 * o.d || flange_at(&part, k).is_some()).then_some((off, k))
            });
            let k = round.min_by(|a, b| a.0.total_cmp(&b.0))?.1;
            Some((id, k, part))
        });
        if let Some((id, e, part)) = rim {
            let found = flange_at(&part, e);
            let wide = opening(&part, e)?.d;
            self.fit_size(d, found, wide);
            let k = Held::hold(&mut d.from, id);
            let local = part.transformed(&to);
            return Some(Stop::Opening(k, EdgeRef::of(&local, e)));
        }
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let cam = self.camera.clone();
        let project = move |v: Vec3| cam.project(v, w, h);
        let cursor = [(at.x - rect.left()) as f64, (at.y - rect.top()) as f64];
        let shown = self.shown_bodies();
        if let Some(p) = pick_snap(&shown, &self.cache, &project, cursor, 10.0, 0.0) {
            return Some(Stop::At(a3(to.point(p))));
        }
        let size = &d.what.sizes[d.what.lines[line].size];
        let Some((id, face, p)) = hit else {
            return self.pipe_in_the_open(d, rect, (o, dir));
        };
        let part = self.world_part(id)?;
        let f = part.faces.get(face)?;
        let (u, v) = f.surface.inverse(p, None);
        let n = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
        Some(Stop::At(a3(to.point(p + n * (0.5 * size.od)))))
    }

    /// A point of a line that has no end yet, clicked beside all bodies: in the plane through
    /// its last stop that faces the viewer most.
    fn pipe_in_the_open(&self, d: &PipesDialog, rect: Rect, ray: (Vec3, Vec3)) -> Option<Stop> {
        let to = self.loft_space(d.edit);
        let Course::Through { stops, .. } = &d.what.lines[d.at].course else {
            return None;
        };
        let last = stops.last()?;
        if stops.len() > 1 && !matches!(last, Stop::At(_)) {
            return None;
        }
        let c = to.inverse().point(d.place(d.at, last)?);
        let (toward, ..) = self.camera.basis();
        let most = (0..3).max_by(|a, b| {
            let off = |k: usize| axis(k).dot(toward).abs();
            off(*a).total_cmp(&off(*b))
        })?;
        let by = on_plane(c, axis(most), ray)?;
        let unit = if crate::units::inches() { 25.4 } else { 1.0 };
        let step = round_step(self.per_point(rect, c)? * 3.0, unit);
        let snap = |v: f64| (v / step).round() * step;
        Some(Stop::At(a3(
            to.point(c + Vec3::new(snap(by.x), snap(by.y), snap(by.z)))
        )))
    }

    /// The size that goes with an opening: that of its flange, or as wide as it is. A line that
    /// has a stop keeps its own.
    fn fit_size(&self, d: &mut PipesDialog, found: Option<(sizes::Size, &'static str)>, wide: f64) {
        let line = d.at;
        let (n, closed) = match &d.what.lines[line].course {
            Course::Through { stops, .. } => {
                let last = matches!(stops.last(), Some(Stop::Opening(..) | Stop::On(_)));
                (stops.len(), stops.len() > 1 && last)
            }
            Course::Lines(_) => (2, true),
        };
        if closed {
            d.another();
        }
        let line = d.at;
        let now = d.what.sizes[d.what.lines[line].size].clone();
        let n = if closed { 0 } else { n };
        if n == 0 {
            let new = match (found, now.size()) {
                (Some((s, class)), _) => Some(PipeSize {
                    class: class.into(),
                    ..PipeSize::of(&s)
                }),
                (None, Some(s)) => {
                    let best = size_for(s.series, wide);
                    (best.at != s.at).then(|| PipeSize {
                        corner: now.corner,
                        class: now.class.clone(),
                        ..PipeSize::of(&best)
                    })
                }
                _ => None,
            };
            if let Some(new) = new {
                d.give(line, new);
            }
        }
        if let Some((s, _)) = found {
            let now = d.what.sizes[d.what.lines[line].size].size();
            if now.is_some_and(|n| n.name == s.name) {
                d.what.lines[line].ends[n.min(1)] = End::Flange;
            }
        }
    }

    fn pipes_hot(&self, d: &PipesDialog, rect: Rect, at: Pos2) -> Option<Hot> {
        let world = self.loft_space(d.edit).inverse();
        if let Some((c, arrows)) = self.pipe_arrows(d, rect) {
            let _ = c;
            let near = (arrows.iter()).map(|(k, [a, b])| (segment_distance(at, *a, *b), *k));
            let best = near.min_by(|a, b| a.0.total_cmp(&b.0));
            if let Some((_, k)) = best.filter(|b| b.0 <= 6.0) {
                return Some(Hot::Arrow(k));
            }
        }
        let mut best: Option<(f32, Hot)> = None;
        for (l, line) in d.what.lines.iter().enumerate() {
            let Course::Through { stops, .. } = &line.course else {
                continue;
            };
            for (k, s) in stops.iter().enumerate() {
                let p = d
                    .place(l, s)
                    .and_then(|p| self.on_screen(rect, world.point(p)));
                let Some(off) = p.map(|p| p.distance(at)) else {
                    continue;
                };
                if off <= 9.0 && best.is_none_or(|b| off < b.0) {
                    best = Some((off, Hot::Stop(l, k)));
                }
            }
        }
        best.map(|b| b.1)
    }

    /// The chosen stop where it is a point, in the world, and its arrows on the screen.
    #[allow(clippy::type_complexity)]
    fn pipe_arrows(&self, d: &PipesDialog, rect: Rect) -> Option<(Vec3, Vec<(usize, [Pos2; 2])>)> {
        let Course::Through { stops, .. } = &d.what.lines.get(d.at)?.course else {
            return None;
        };
        let Stop::At(p) = stops.get(d.stop?)? else {
            return None;
        };
        let c = self.loft_space(d.edit).inverse().point(v3(*p));
        let per = self.per_point(rect, c)?;
        let arrow = |k: usize| {
            let a = self.on_screen(rect, c + axis(k) * (0.16 * ARM * per))?;
            let b = self.on_screen(rect, c + axis(k) * (ARM * per))?;
            // (seen along itself an arrow is a dot)
            ((b - a).length() > 12.0).then_some((k, [a, b]))
        };
        Some((c, (0..3).filter_map(arrow).collect()))
    }

    /// The run the window is open on, whose new shape is drawn in its place.
    pub(super) fn pipes_anew(&self) -> Option<u64> {
        let d = self.pipes.as_ref().filter(|d| d.hides)?;
        d.edit
    }

    /// Whether a point is under the pointer or being dragged.
    pub(super) fn pipes_busy(&self) -> bool {
        let d = self.pipes.as_ref();
        d.is_some_and(|d| d.grab.is_some() || d.hot.is_some())
    }

    /// Drags the points; before the view takes the drag for itself.
    pub(super) fn pipes_input(&mut self, ui: &egui::Ui, rect: Rect, resp: &egui::Response) {
        let Some(mut d) = self.pipes.take() else {
            return;
        };
        self.drag_pipes(&mut d, ui, rect, resp);
        self.pipes = Some(d);
    }

    fn drag_pipes(&self, d: &mut PipesDialog, ui: &egui::Ui, rect: Rect, resp: &egui::Response) {
        let to = self.loft_space(d.edit);
        d.hot = None;
        if let Some(g) = d.grab.take() {
            d.hot = Some(g.hot);
            let held = resp.dragged_by(PointerButton::Primary);
            let Some(p) = resp.interact_pointer_pos().filter(|_| held) else {
                return;
            };
            let ray = self.view_ray(rect, p);
            let free = ui.input(|i| i.modifiers.command);
            let unit = if crate::units::inches() { 25.4 } else { 1.0 };
            let step = round_step(self.per_point(rect, g.centre).unwrap_or(1e-3) * 3.0, unit);
            let snap = |v: f64| if free { v } else { (v / step).round() * step };
            let by = match g.hot {
                Hot::Stop(..) => on_plane(g.centre, g.way, ray).map(|d| d - g.from),
                Hot::Arrow(_) => along(g.centre, g.way, ray).map(|d| g.way * snap(d - g.from.x)),
            };
            if let (Some(by), Some(k)) = (by, d.stop) {
                let p = to.point(g.centre + by);
                if let Course::Through { stops, .. } = &mut d.line().course {
                    if let Some(Stop::At(q)) = stops.get_mut(k) {
                        *q = a3(p);
                    }
                }
            }
            d.grab = Some(g);
            ui.ctx().request_repaint();
            return;
        }
        d.hot = resp.hover_pos().and_then(|p| self.pipes_hot(d, rect, p));
        if resp.clicked_by(PointerButton::Primary) {
            if let Some(Hot::Stop(l, k)) = d.hot {
                (d.at, d.stop, d.said) = (l, Some(k), None);
            }
        }
        if !resp.drag_started_by(PointerButton::Primary) {
            return;
        }
        let Some(p) = ui.input(|i| i.pointer.press_origin()) else {
            return;
        };
        let Some(hot) = self.pipes_hot(d, rect, p) else {
            return;
        };
        if let Hot::Stop(l, s) = hot {
            (d.at, d.stop) = (l, Some(s));
        }
        let Some((c, _)) = self.pipe_arrows(d, rect) else {
            return;
        };
        let ray = self.view_ray(rect, p);
        let (toward, ..) = self.camera.basis();
        let taken = match hot {
            Hot::Stop(..) => on_plane(c, toward, ray).map(|d| (toward, d)),
            Hot::Arrow(k) => along(c, axis(k), ray).map(|d| (axis(k), Vec3::new(d, 0.0, 0.0))),
        };
        if let Some((way, from)) = taken {
            d.hot = Some(hot);
            d.grab = Some(Grab {
                hot,
                centre: c,
                way,
                from,
            });
        }
    }

    /// Draws the run as it will be, its stops and the arrows of the chosen one.
    pub(super) fn draw_pipes(&self, ui: &egui::Ui, rect: Rect) {
        let Some(d) = &self.pipes else { return };
        let world = self.loft_space(d.edit).inverse();
        let painter = ui.painter_at(rect);
        let pal = crate::ui::palette(ui.ctx());
        let on = |p: Vec3| self.on_screen(rect, world.point(p));
        // a stroke as wide as what it stands for
        let band = |line: &[Vec3], wide: f64, color: Color32| {
            let pts: Option<Vec<Pos2>> = line.iter().map(|p| on(*p)).collect();
            let per = line
                .first()
                .and_then(|p| self.per_point(rect, world.point(*p)));
            if let (Some(pts), Some(per)) = (pts, per) {
                let w = ((wide / per) as f32).clamp(2.0, 400.0);
                painter.add(Shape::line(pts, Stroke::new(w, color)));
            }
        };
        let bits = |path: &[Bit]| -> Vec<Vec3> {
            let mut out: Vec<Vec3> = path.first().map(Bit::start).into_iter().collect();
            for b in path {
                let n = ((b.turn() / 0.12).ceil() as usize).max(1);
                out.extend((1..=n).map(|i| b.at(i as f64 / n as f64)));
            }
            out
        };
        if let Ok(s) = &d.shown {
            let chosen = |leg: usize| s.of.get(leg) == Some(&d.at);
            // (the body itself is seen as long as it is as it was: only the line chosen is
            // marked on it)
            let as_it_was = d.edit.is_some() && self.pipes_anew().is_none();
            let faint = if as_it_was { 0.4 } else { 1.0 };
            for p in &s.laid.pieces {
                if as_it_was && !chosen(p.leg) {
                    continue;
                }
                let base = if chosen(p.leg) {
                    pal.accent
                } else {
                    pal.text_faint
                };
                let pipe = base.gamma_multiply(0.45 * faint);
                let fitting = base.gamma_multiply(0.75 * faint);
                let (f, od) = (&p.at, s.wide[p.spec]);
                match &p.kind {
                    Kind::Pipe { .. } => band(&bits(&p.path), od, pipe),
                    Kind::Elbow => band(&bits(&p.path), od, fitting),
                    Kind::Tee { to, c, m } => {
                        band(&[f.o - f.x * *c, f.o + f.x * *c], od, fitting);
                        let wall = f.o + f.z * (0.5 * od).min(*m);
                        band(&[wall, f.o + f.z * *m], s.wide[*to], fitting);
                    }
                    Kind::Reducer { to, long } => {
                        let n = 8;
                        for i in 0..n {
                            let t = (f64::from(i) + 0.5) / f64::from(n);
                            let wide = od + (s.wide[*to] - od) * t;
                            let at = |i: i32| f.o + f.z * (long * f64::from(i) / f64::from(n));
                            band(&[at(i), at(i + 1)], wide, fitting);
                        }
                    }
                    Kind::Cap { long } => band(&[f.o, f.o + f.z * *long], od, fitting),
                    Kind::Flange(x) | Kind::BlindFlange(x) => {
                        // the plate by its two rims, the neck as the pipe
                        for z in [0.0, x.thick] {
                            let rim = (0..=36).filter_map(|i| {
                                let (sin, cos) = (f64::from(i) * 10.0).to_radians().sin_cos();
                                on(f.at(0.5 * x.d * cos, 0.5 * x.d * sin, z))
                            });
                            let rim: Vec<Pos2> = rim.collect();
                            painter.add(Shape::line(rim, Stroke::new(1.6_f32, base)));
                        }
                        if matches!(p.kind, Kind::Flange(_)) {
                            band(&[f.o, f.o + f.z * x.height], od, fitting);
                        }
                    }
                    Kind::Gasket { .. } => {}
                }
            }
            for c in &s.laid.clashes {
                if let Some(p) = on(*c) {
                    painter.circle_stroke(p, 11.0, Stroke::new(2.0_f32, pal.warn));
                }
            }
        } else if let Err(w) = &d.shown {
            // the way from stop to stop, and where it does not go
            for (l, line) in d.what.lines.iter().enumerate() {
                if let Course::Through { stops, .. } = &line.course {
                    let pts: Vec<Pos2> = (stops.iter())
                        .filter_map(|s| d.place(l, s).and_then(on))
                        .collect();
                    painter.add(Shape::line(pts, Stroke::new(1.5_f32, pal.text_faint)));
                }
            }
            if let Some(p) = on(w.at).filter(|_| !w.what.is_empty()) {
                painter.circle_stroke(p, 12.0, Stroke::new(2.0_f32, pal.danger));
            }
        }
        for (l, line) in d.what.lines.iter().enumerate() {
            let Course::Through { stops, .. } = &line.course else {
                continue;
            };
            for (k, s) in stops.iter().enumerate() {
                let Some(p) = d.place(l, s).and_then(on) else {
                    continue;
                };
                let picked = l == d.at && d.stop == Some(k);
                let hot = d.hot == Some(Hot::Stop(l, k));
                let fill = match (picked, l == d.at) {
                    (true, _) => GOLD,
                    (_, true) => pal.accent,
                    _ => pal.text_faint,
                };
                let r = if picked || hot { 6.0 } else { 4.5 };
                let rim = Stroke::new(1.4_f32, pal.panel);
                match s {
                    Stop::At(_) => painter.circle(p, r, fill, rim),
                    _ => painter.rect(
                        Rect::from_center_size(p, Vec2::splat(1.8 * r)),
                        2.0,
                        fill,
                        rim,
                        egui::StrokeKind::Middle,
                    ),
                };
            }
        }
        if let Some((_, arrows)) = self.pipe_arrows(d, rect) {
            for (k, [a, b]) in arrows {
                let (name, base) = super::netpoints::ARROWS[k];
                let hot = d.hot == Some(Hot::Arrow(k));
                let color = if hot { GOLD } else { base };
                let way = (b - a).normalized();
                let side = Vec2::new(-way.y, way.x) * 5.0;
                painter.line_segment([a, b - way * 7.0], Stroke::new(2.4_f32, color));
                painter.add(Shape::convex_polygon(
                    vec![b + way * 5.0, b - way * 8.0 + side, b - way * 8.0 - side],
                    color,
                    Stroke::NONE,
                ));
                let font = egui::FontId::proportional(12.0);
                let middle = egui::Align2::CENTER_CENTER;
                painter.text(b + way * 14.0, middle, name, font, color);
            }
        }
        if d.hot.is_some() {
            ui.ctx().set_cursor_icon(match d.grab {
                Some(_) => egui::CursorIcon::Grabbing,
                None => egui::CursorIcon::Grab,
            });
        }
    }

    /// Takes the line shown round all bodies between its stops, by points of its own; what came
    /// of it is said.
    fn round_bodies(&self, d: &mut PipesDialog) -> String {
        let to = self.loft_space(d.edit);
        let line = &d.what.lines[d.at];
        let Course::Through { stops, .. } = &line.course else {
            return String::new();
        };
        let size = &d.what.sizes[line.size];
        let wide = 0.5 * size.od;
        // as much room again as a tenth of the pipe, for insulation and hands
        let room = wide + (0.1 * size.od).max(5.0);
        let Ok(ready) = d.what.ready_of(&d.parts) else {
            return "the line does not go yet".into();
        };
        let Some(leg) = ready.of.iter().position(|l| *l == d.at) else {
            return "two points are needed".into();
        };
        let leg = &ready.legs[leg];
        let n = leg.path.len();
        // (its first and last stretch stay: they leave the openings)
        let opens = [0, stops.len() - 1].map(|k| !matches!(stops[k], Stop::At(_)));
        let first = Place {
            at: leg.path[0],
            out: opens[0].then(|| unit(leg.path[1] - leg.path[0])),
        };
        let last = Place {
            at: leg.path[n - 1],
            out: opens[1].then(|| unit(leg.path[n - 2] - leg.path[n - 1])),
        };
        let mut trees = Vec::new();
        let mut more: [Vec<f64>; 3] = Default::default();
        for b in self.shown_bodies().iter() {
            let Some(built) = self.cache.get(b.id).filter(|_| Some(b.id) != d.edit) else {
                continue;
            };
            if built.mesh.triangles.is_empty() {
                continue;
            }
            let there = b.world_xform().then(&to);
            let mut m = (*built.mesh).clone();
            m.normals.clear();
            for v in &mut m.vertices {
                *v = there.point(*v);
            }
            let Some((lo, hi)) = m.bounds() else { continue };
            for (k, (l, h)) in [(lo.x, hi.x), (lo.y, hi.y), (lo.z, hi.z)]
                .into_iter()
                .enumerate()
            {
                more[k].extend([l - 1.02 * room, h + 1.02 * room]);
            }
            trees.push(Tree::new(&m));
        }
        if trees.is_empty() {
            return "there is nothing in its way".into();
        }
        for v in &mut more {
            v.sort_by(f64::total_cmp);
            v.dedup_by(|a, b| (*a - *b).abs() < 0.5 * wide);
            v.truncate(24);
        }
        let spec = &ready.specs[line.size];
        let (nurbix_brep::piping::Corner::Elbow(r) | nurbix_brep::piping::Corner::Bend(r)) =
            spec.corner;
        // out of an opening it goes as far as it does now, or to where it may turn
        let lead = |k: usize| {
            let flange = match (line.ends[k], spec.flange) {
                (End::Flange | End::Blind, Some(f)) => f.height + f.thick + d.what.gasket,
                _ => 0.0,
            };
            (flange + r).max(d.what.lead)
        };
        let want = Want {
            lead: [lead(0), lead(1)],
            least: 2.0 * r,
            more: [&more[0], &more[1], &more[2]],
        };
        // (points the user gave stay; those of a search before do not)
        let own: Vec<Vec3> = (stops[1..stops.len() - 1].iter())
            .filter_map(|s| match s {
                Stop::At(p) if !d.found.contains(p) => Some(v3(*p)),
                _ => None,
            })
            .collect();
        let free = |a: Vec3, b: Vec3| {
            // (a stretch that leaves an opening is as near to its body as it must be)
            let own = |p: &Place, q: Vec3| p.out.is_some() && (p.at - q).length() < 1e-9;
            if own(&first, a) || own(&last, a) || own(&first, b) || own(&last, b) {
                return true;
            }
            clear(&trees, a, b, room)
        };
        let mut all = vec![first];
        all.extend(own.iter().map(|p| Place { at: *p, out: None }));
        all.push(last);
        let Some(mut way) = square(&all, &want, &free) else {
            return "no way round the bodies was found: give it a point to go through".into();
        };
        let n = way.len() - 2;
        // (those it goes straight through lie between its corners)
        let mut from = 0;
        for p in &own {
            let on = |k: &usize| {
                let (a, b) = (way[*k], way[*k + 1]);
                (*p - a).length() + (b - *p).length() - (b - a).length() < 1e-6
            };
            let Some(k) = (from..way.len() - 1).find(on) else {
                continue;
            };
            let corner = [k, k + 1]
                .into_iter()
                .find(|c| (way[*c] - *p).length() < 1e-6);
            from = corner.unwrap_or(k + 1);
            if corner.is_none() {
                way.insert(k + 1, *p);
            }
        }
        let inner: Vec<Vec3> = way[1..way.len() - 1].to_vec();
        let found = inner
            .iter()
            .filter(|p| !own.iter().any(|o| (*o - **p).length() < 1e-6));
        d.found = found.map(|p| a3(*p)).collect();
        let inner = inner.iter().map(|p| Stop::At(a3(*p)));
        if let Course::Through { stops, square } = &mut d.line().course {
            let end = stops.pop();
            stops.truncate(1);
            stops.extend(inner);
            stops.extend(end);
            *square = true;
        }
        d.stop = None;
        format!("the line goes round all bodies with {n} corners")
    }

    /// Works out the parts of the run `id` again where they are no longer remembered.
    pub(super) fn count_pipes(&mut self, id: u64) {
        let of = self.bodies.iter().find(|b| b.id == id).map(|b| &b.geom);
        let Some(Geometry::Linked {
            from,
            make: Make::Pipes(p),
        }) = of
        else {
            return;
        };
        let (from, p) = (from.clone(), p.clone());
        self.run_task(tr("Parts list").into(), &[id], move || {
            let made = p.made(&from).err();
            Box::new(move |app: &mut NurbixApp| {
                app.status = made.map_or(String::new(), |e| tr_said(&e));
            })
        });
    }
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// Whether the stretch from `a` to `b` stays `room` off all meshes, by steps as long as the
/// nearest of them is off.
fn clear(trees: &[Tree], a: Vec3, b: Vec3, room: f64) -> bool {
    let long = (b - a).length();
    if long < 1e-9 {
        return true;
    }
    let way = (b - a) * (1.0 / long);
    trees.iter().all(|t| {
        let mut s = 0.0;
        loop {
            let near = t.near(a + way * s, 0.0, room + long - s);
            let Some(off) = near.first().map(|n| n.0) else {
                return true;
            };
            if off < room {
                return false;
            }
            if s >= long {
                return true;
            }
            s = (s + (off - room).max(0.02 * room)).min(long);
        }
    })
}

/// The stops of the line shown; whether a way round the bodies is asked for.
fn stops_ui(ui: &mut egui::Ui, d: &mut PipesDialog, names: &[String]) -> bool {
    let at = d.at;
    let mut out = None;
    let Course::Through { stops, .. } = &mut d.what.lines[at].course else {
        ui.weak(tr(
            "Runs along the lines of the body picked; where they meet, its fittings go.",
        ));
        return false;
    };
    for (k, s) in stops.iter_mut().enumerate() {
        ui.horizontal(|ui| {
            let picked = d.stop == Some(k);
            let text = match s {
                Stop::Opening(b, _) => {
                    let name = names.get(*b).map_or("", |n| n.as_str());
                    tf!("{}: opening of {}", k + 1, name)
                }
                Stop::On(_) => tf!("{}: on this run", k + 1),
                Stop::At(_) => format!("{}:", k + 1),
            };
            if ui
                .add(egui::Button::selectable(picked, text).truncate())
                .clicked()
            {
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
        stops.remove(k);
        d.stop = None;
    }
    ui.weak(match stops.len() {
        0 => tr("Click where the line begins: the rim of an opening, or a place on this run."),
        1 => tr("Click where it ends, or a point it goes through."),
        _ => tr("Click more points for it to go through and drag them, or the next opening for another line."),
    });
    let tip = tr("Looks for a way along the axes that stays clear of all bodies shown, and puts its corners here as points");
    let can = stops.len() > 1;
    let asked = ui.add_enabled(can, egui::Button::new(tr("Find a way round the bodies")));
    asked.on_hover_text(tip).clicked()
}
