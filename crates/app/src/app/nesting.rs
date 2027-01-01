//! CAM ▸ Nesting: the project's flat parts and bent sheets laid out on sheets to cut them from
//! (see [`crate::nesting`]), shown as they lie, written as DXF or SVG, as a cutting list, and
//! handed to the 2D cutting for a program.

use super::work::stamp;
use super::NurbixApp;
use crate::i18n::{tf, tr, tr_said};
use crate::model::Geometry;
use crate::nesting::{
    page, used_line, Curve, Done, Kind, Nesting, Outline, Outlines, Plate, Row, Used, Wanted, Way,
};
use crate::sketch::{SketchData, SketchOp, SketchPlane};
use crate::tooling::num;
use crate::units::len;
use eframe::egui::{self, pos2, vec2, Color32, FontId, Pos2, Rect, RichText, Sense, Stroke};
use nurbix_mesh::offset2d::inside;
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{channel, Receiver, TryRecvError};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

type P = [f64; 2];
/// What an outline was made of: the body as it stood, and its density.
type Stamp = (u64, u64);
/// A body laid flat.
type Flat = (u64, Stamp, Result<Outline, String>);

#[derive(Default)]
pub(super) struct NestState {
    pub open: bool,
    /// The settings as the last undo step has them.
    pub rest: Option<Nesting>,
    outlines: Arc<Outlines>,
    stamps: HashMap<u64, Stamp>,
    flattening: Option<Receiver<Vec<Flat>>>,
    /// What is done once the outlines are there.
    then: Option<Then>,
    run: Option<Run>,
    shapes: HashMap<u64, (u64, Arc<Shape>)>,
    zoom: f32,
    /// The part pointed at, in the list or on a sheet.
    over: Option<u64>,
    said: Option<String>,
    /// The window makes room for the side panel.
    aside: bool,
}

enum Then {
    Add(Vec<u64>),
    Lay,
}

/// Layouts being looked for.
struct Run {
    best: Arc<Mutex<Option<Done>>>,
    stop: Arc<AtomicBool>,
    end: Receiver<Result<Done, String>>,
    since: Instant,
    seconds: f64,
}

impl Drop for Run {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

/// A part as it is drawn.
struct Shape {
    fill: Vec<[P; 3]>,
    loops: Vec<Vec<P>>,
    bends: Vec<[P; 2]>,
    /// Where its number stands, and how high that may be.
    label: (P, f64),
}

/// What the window asks for.
enum Ask {
    Picked,
    All,
    Lay,
    Stop,
    Pick(u64),
    Cut(usize),
    Save(Option<usize>, bool),
    List,
}

/// Sizes sheets are sold in (mm).
const USUAL: [P; 6] = [
    [1000.0, 500.0],
    [2000.0, 1000.0],
    [2440.0, 1220.0],
    [2500.0, 1250.0],
    [3000.0, 1500.0],
    [4000.0, 2000.0],
];

impl NurbixApp {
    /// What is wanted is flattened in the background; whether all of it is there.
    fn nest_outlines(&mut self) -> bool {
        let st = &mut self.nesting;
        if let Some(rx) = &st.flattening {
            match rx.try_recv() {
                Ok(all) => {
                    let out = Arc::make_mut(&mut st.outlines);
                    for (b, of, o) in all {
                        st.stamps.insert(b, of);
                        out.insert(b, o);
                    }
                    st.flattening = None;
                }
                Err(TryRecvError::Empty) => return false,
                Err(TryRecvError::Disconnected) => {
                    // (one of them could not be worked out at all: none is asked for again)
                    st.flattening = None;
                    st.then = None;
                    st.said = Some(tr("The parts could not be laid flat").into());
                    return false;
                }
            }
        }
        let mut ids = self
            .settings
            .nesting
            .as_ref()
            .map_or(Vec::new(), Nesting::bodies);
        if let Some(Then::Add(more)) = &self.nesting.then {
            ids.extend(more);
        }
        let mut need = Vec::new();
        for b in self.bodies.iter().filter(|b| ids.contains(&b.id)) {
            let now = (stamp(b), b.density.to_bits());
            let known = self.nesting.stamps.get(&b.id) == Some(&now);
            if !known && !need.iter().any(|n: &(u64, Stamp, Wanted)| n.0 == b.id) {
                need.push((b.id, now, Wanted::of(b, &self.cache)));
            }
        }
        if need.is_empty() {
            return true;
        }
        let (tx, rx) = channel();
        let work = move || {
            let made = need.into_iter().map(|(b, of, w)| (b, of, Outline::new(&w)));
            drop(tx.send(made.collect()));
        };
        self.nesting.flattening = Some(rx);
        if self.work.inline {
            work();
            return self.nest_outlines();
        }
        std::thread::spawn(work);
        false
    }

    /// Goes on with what waited for the outlines, and takes the layouts found.
    fn nest_step(&mut self) {
        if let Some(run) = &self.nesting.run {
            match run.end.try_recv() {
                Ok(made) => {
                    self.nesting.run = None;
                    self.nest_done(made);
                }
                Err(TryRecvError::Empty) => {}
                Err(TryRecvError::Disconnected) => {
                    self.nesting.run = None;
                    self.nesting.said = Some(tr("No layout came out").into());
                }
            }
        }
        if !self.nest_outlines() {
            return;
        }
        match self.nesting.then.take() {
            Some(Then::Add(ids)) => {
                let out = self.nesting.outlines.clone();
                let flat = |b: &u64| matches!(out.get(b), Some(Ok(_)));
                let (good, bad): (Vec<u64>, Vec<u64>) = ids.iter().partition(|b| flat(b));
                let n = self.settings.nesting.get_or_insert_default();
                n.add(&good, &out);
                self.nesting.said = (!bad.is_empty()).then(|| {
                    let names: Vec<String> =
                        bad.iter().take(4).map(|b| self.nest_name(*b)).collect();
                    let names = names.join(", ");
                    match bad.len().saturating_sub(4) {
                        0 => tf!("Left out, not flat: {}", names),
                        more => tf!("Left out, not flat: {} and {} more", names, more),
                    }
                });
            }
            Some(Then::Lay) => self.nest_run(),
            None => {}
        }
    }

    fn nest_name(&self, body: u64) -> String {
        let b = self.bodies.iter().find(|b| b.id == body);
        b.map_or_else(|| tr("no longer there").into(), |b| b.name.clone())
    }

    /// Looks for a layout of what there is.
    fn nest_run(&mut self) {
        let out = self.nesting.outlines.clone();
        let Some(n) = &mut self.settings.nesting else {
            return;
        };
        let there = |id: u64| self.bodies.iter().any(|b| b.id == id);
        n.sort_out(&out, there);
        let n = n.clone();
        self.nesting.said = None;
        let (tx, end) = channel();
        let run = Run {
            best: Arc::default(),
            stop: Arc::default(),
            end,
            since: Instant::now(),
            seconds: n.seconds,
        };
        let (best, stop) = (run.best.clone(), run.stop.clone());
        let work = move || {
            let made = n.lay(&out, &|d| {
                if let Ok(mut b) = best.lock() {
                    *b = Some(d);
                }
                stop.load(Ordering::Relaxed)
            });
            drop(tx.send(made));
        };
        if self.work.inline {
            work();
            if let Ok(made) = run.end.try_recv() {
                self.nest_done(made);
            }
            return;
        }
        std::thread::spawn(work);
        self.nesting.run = Some(run);
    }

    fn nest_done(&mut self, made: Result<Done, String>) {
        match made {
            Ok(d) => {
                self.status = match d.left.is_empty() {
                    true => tf!(
                        "Nesting: {} parts on {} sheets",
                        parts_of(&d),
                        d.sheets.len()
                    ),
                    false => tf!(
                        "Nesting: {} parts on {} sheets, {} found no place",
                        parts_of(&d),
                        d.sheets.len(),
                        d.left.iter().map(|l| l.1).sum::<usize>()
                    ),
                };
                if let Some(n) = &mut self.settings.nesting {
                    n.done = Some(d);
                }
                // (a program of a sheet was of the layout before)
                if self.cut2d.from.take().is_some() {
                    self.cut2d.plan = None;
                }
            }
            Err(e) => self.nesting.said = Some(tr_said(&e)),
        }
    }

    /// What is cut out of sheet `k` of the nesting, and how thick it is.
    pub(super) fn nest_sheet(&self, k: usize) -> Option<(Vec<Vec<P>>, f64)> {
        let s = self.nest_sheets().get(k)?;
        Some((s.loops(&self.nesting.outlines), s.thick))
    }

    /// The sheets laid out.
    pub(super) fn nest_sheets(&self) -> &[Used] {
        let n = self.settings.nesting.as_ref().and_then(|n| n.done.as_ref());
        n.map_or(&[], |d| &d.sheets)
    }

    pub(super) fn nesting_ui(&mut self, ctx: &egui::Context) {
        if !self.nesting.open {
            return;
        }
        if self.nesting.zoom <= 0.0 {
            self.nesting.zoom = 1.0;
        }
        self.nest_step();
        let st = &self.nesting;
        if st.run.is_some() || st.flattening.is_some() || st.then.is_some() {
            ctx.request_repaint_after(Duration::from_millis(80));
        }
        let was = self.settings.nesting.clone();
        let mut n = was.clone().unwrap_or_default();
        let found = self
            .nesting
            .run
            .as_ref()
            .and_then(|r| r.best.lock().ok()?.clone());
        let shown = found.or_else(|| n.done.clone());
        let (mut ask, mut close) = (Vec::new(), false);
        let picked = self.picked_bodies().len();
        let look = Look {
            names: self.bodies.iter().map(|b| (b.id, b.name.clone())).collect(),
            colours: self.bodies.iter().map(|b| (b.id, b.color)).collect(),
            cut: self.cut2d.from.zip(self.cut2d.plan.as_ref().map(|p| &p.0)),
        };
        crate::ui::task_window(tr("Nesting"))
            .floating(1030.0, 660.0)
            .aside(std::mem::take(&mut self.nesting.aside))
            .show(ctx, |ui| {
                let high = (ctx.content_rect().height() - 200.0).clamp(260.0, 620.0);
                let wide = ui.available_width();
                let row = egui::Layout::left_to_right(egui::Align::Min);
                let st = &mut self.nesting;
                let over = st.over.take();
                ui.allocate_ui_with_layout(vec2(wide, high), row, |ui| {
                    ui.set_max_height(high);
                    let column = |ui: &mut egui::Ui, w: f32, add: &mut dyn FnMut(&mut egui::Ui)| {
                        let down = egui::Layout::top_down(egui::Align::Min);
                        ui.allocate_ui_with_layout(vec2(w, high), down, |ui| {
                            ui.set_min_size(vec2(w, high));
                            ui.set_max_width(w);
                            add(ui);
                        });
                    };
                    let left = 300.0;
                    let rest = wide - left - 2.0 * ui.spacing().item_spacing.x - 6.0;
                    column(ui, left, &mut |ui| {
                        egui::ScrollArea::vertical()
                            .id_salt("nest-what")
                            .auto_shrink(false)
                            .show(ui, |ui| {
                                ui.set_max_width(left - 14.0);
                                parts(ui, st, &mut n, &look, (picked, over), &mut ask);
                                sheets(ui, st, &mut n);
                                rules(ui, &mut n);
                            });
                    });
                    ui.separator();
                    column(ui, rest, &mut |ui| match &shown {
                        Some(d) => canvas(ui, st, d, &n, &look, over, &mut ask),
                        None => {
                            ui.add_space(0.4 * high);
                            ui.vertical_centered(|ui| {
                                ui.weak(match n.rows.is_empty() {
                                    true => tr("Take the parts to cut into the list on the left: plates and bent sheets, which are laid flat for it."),
                                    false => tr("Press Lay out to see how the parts lie on the sheets."),
                                });
                            });
                        }
                    });
                });
                ui.separator();
                close = bottom(ui, st, &n, shown.as_ref(), &mut ask);
            });
        if was.as_ref() != Some(&n) && !(was.is_none() && n == Nesting::default()) {
            self.settings.nesting = Some(n);
            self.dirty = true;
        }
        if close {
            (self.nesting.open, self.nesting.run) = (false, None);
        }
        for a in ask {
            self.nest_do(a);
        }
    }

    fn nest_do(&mut self, a: Ask) {
        match a {
            Ask::Picked => self.nesting.then = Some(Then::Add(self.picked_bodies())),
            Ask::All => {
                let all = self.bodies.iter().filter(|b| b.visible && !b.used);
                self.nesting.then = Some(Then::Add(all.map(|b| b.id).collect()));
            }
            Ask::Lay => self.nesting.then = Some(Then::Lay),
            Ask::Stop => {
                if let Some(r) = &self.nesting.run {
                    r.stop.store(true, Ordering::Relaxed);
                }
            }
            Ask::Pick(b) => self.pick_bodies(&[b]),
            Ask::Cut(k) => {
                (self.cut2d.from, self.cut2d.open) = (Some(k), true);
                self.nesting.aside = true;
                self.cut2d_generate();
            }
            Ask::Save(only, svg) => self.nest_save(only, svg),
            Ask::List => {
                let Some(path) = rfd::FileDialog::new()
                    .add_filter("HTML", &["html"])
                    .set_file_name("cutting-list.html")
                    .save_file()
                else {
                    return;
                };
                let Some(n) = &self.settings.nesting else {
                    return;
                };
                let name = |b: u64| self.nest_name(b);
                let html = page(n, &self.nesting.outlines, &name, tr("Cutting list"));
                self.status = match std::fs::write(&path, html) {
                    Ok(()) => tf!("Wrote {}", path.display()),
                    Err(e) => tf!("Could not write {}: {}", path.display(), e),
                };
            }
        }
    }

    /// Writes the sheets (or one of them) as drawings, a file each.
    fn nest_save(&mut self, only: Option<usize>, svg: bool) {
        let ending = if svg { "svg" } else { "dxf" };
        let of: Vec<usize> = match only {
            Some(k) => vec![k],
            None => (0..self.nest_sheets().len()).collect(),
        };
        let named = |k: usize| format!("sheet-{}.{ending}", k + 1);
        let paths = match of[..] {
            [] => return,
            [k] => rfd::FileDialog::new()
                .add_filter(ending.to_uppercase(), &[ending])
                .set_file_name(named(k))
                .save_file()
                .map(|p| vec![p]),
            _ => (rfd::FileDialog::new().pick_folder())
                .map(|d| of.iter().map(|k| d.join(named(*k))).collect()),
        };
        let Some(paths) = paths else { return };
        let out = &self.nesting.outlines;
        for (k, path) in of.iter().zip(&paths) {
            let s = &self.nest_sheets()[*k];
            let name = |b: u64| self.nest_name(b);
            let text = match svg {
                true => s.to_svg(out, name),
                false => s.to_dxf(out, name),
            };
            if let Err(e) = std::fs::write(path, text) {
                self.status = tf!("Could not write {}: {}", path.display(), e);
                return;
            }
        }
        self.status = match &paths[..] {
            [one] => tf!("Wrote {}", one.display()),
            all => {
                let folder = all[0].parent().unwrap_or(&all[0]).display().to_string();
                tf!("{} files written to {}", all.len(), folder)
            }
        };
    }

    /// `--demo nesting`: brackets, rings, discs, straps and a folded channel out of a leftover
    /// and whole sheets; `nesting-cut` with a sheet's cuts beside it, `nesting-empty` before
    /// anything is taken in.
    pub(super) fn demo_nesting(&mut self, d: &str) {
        self.work.inline = d != "nesting-empty";
        let sheet = nurbix_brep::sheet::SheetMetal::default();
        let thick = sheet.thickness;
        let mut x = 0.0;
        let mut ids = Vec::new();
        for (name, outline, holes, wide) in [
            (
                "Bracket",
                &[
                    [0.0, 0.0],
                    [150.0, 0.0],
                    [150.0, 40.0],
                    [60.0, 40.0],
                    [40.0, 60.0],
                    [40.0, 130.0],
                    [0.0, 130.0],
                ][..],
                &[[20.0, 20.0, 6.0], [130.0, 20.0, 6.0], [20.0, 110.0, 6.0]][..],
                170.0,
            ),
            (
                "Ring",
                &[],
                &[[90.0, 90.0, 90.0], [90.0, 90.0, 62.0]],
                200.0,
            ),
            (
                "Disc",
                &[],
                &[[50.0, 50.0, 50.0], [50.0, 50.0, 12.0]],
                120.0,
            ),
            (
                "Gusset",
                &[
                    [0.0, 0.0],
                    [110.0, 0.0],
                    [110.0, 15.0],
                    [15.0, 110.0],
                    [0.0, 110.0],
                ],
                &[[28.0, 28.0, 8.0]],
                130.0,
            ),
            (
                "Strap",
                &[[0.0, 0.0], [260.0, 0.0], [260.0, 32.0], [0.0, 32.0]],
                &[[16.0, 16.0, 5.5], [130.0, 16.0, 5.5], [244.0, 16.0, 5.5]],
                280.0,
            ),
        ] {
            let mut data = SketchData::new(SketchPlane::Xy);
            let p: Vec<_> = outline
                .iter()
                .map(|p| data.sk.add_point(p[0], p[1]))
                .collect();
            for k in 0..p.len() {
                data.sk.add_line(p[k], p[(k + 1) % p.len()]);
            }
            for h in holes {
                let c = data.sk.add_point(h[0], h[1]);
                data.sk.add_circle(c, h[2]);
            }
            let (data, op) = (Arc::new(data), SketchOp::Extrude { depth: thick });
            let id = self.add(Geometry::Sketch { data, op }, [x, 0.0, 0.0]);
            self.rename(id, tr(name).into());
            ids.push(id);
            x += wide;
        }
        let id = self.add(Geometry::SheetMetal(sheet), [x, 0.0, 0.0]);
        self.rename(id, tr("Channel").into());
        ids.push(id);
        self.fit_view();
        self.nesting.open = true;
        if d == "nesting-empty" {
            return;
        }
        self.nesting.then = Some(Then::Add(ids));
        self.nest_step();
        let n = self.settings.nesting.get_or_insert_default();
        for (r, count) in n.rows.iter_mut().zip([9, 4, 12, 14, 10, 6]) {
            (r.count, r.turns) = (count, Way::Quarters);
        }
        let plate = |size: P, count: usize| Plate {
            size,
            count,
            thick: 0.0,
            density: 0.0,
        };
        n.sheets = vec![plate([700.0, 450.0], 1), plate([1000.0, 500.0], 0)];
        n.seconds = 3.0;
        self.nest_do(Ask::Lay);
        self.nest_step();
        if d == "nesting-cut" {
            use nurbix_mesh::cut2d::{Cut2dParams, Machine};
            self.cut2d.params = Cut2dParams::new(Machine::Laser);
            self.nest_do(Ask::Cut(1));
        }
    }
}

fn parts_of(d: &Done) -> usize {
    d.sheets.iter().map(|s| s.parts.len()).sum()
}

/// What the window knows of the bodies, and the cutting planned of a sheet.
struct Look<'a> {
    names: HashMap<u64, String>,
    colours: HashMap<u64, [f32; 3]>,
    cut: Option<(usize, &'a nurbix_mesh::cut2d::Cut2d)>,
}

impl Look<'_> {
    fn name(&self, b: u64) -> String {
        let n = self.names.get(&b).cloned();
        n.unwrap_or_else(|| tr("no longer there").into())
    }

    fn colour(&self, b: u64) -> Color32 {
        let c = self.colours.get(&b).copied().unwrap_or([0.5; 3]);
        let [r, g, b] = c.map(|v| (v.clamp(0.0, 1.0) * 255.0) as u8);
        Color32::from_rgb(r, g, b)
    }
}

fn size_text(s: P, thick: f64) -> String {
    let few = |v: f64| num((v * 10.0).round() / 10.0);
    format!("{} × {} × {}", few(s[0]), few(s[1]), few(thick))
}

/// A button with a cross that takes something away, at the right end of a line.
fn cross(ui: &mut egui::Ui, hint: &str) -> bool {
    let to_left = egui::Layout::right_to_left(egui::Align::Center);
    ui.with_layout(to_left, |ui| {
        ui.small_button("×").on_hover_text(hint).clicked()
    })
    .inner
}

/// The parts to cut: how many, how they may lie.
fn parts(
    ui: &mut egui::Ui,
    st: &mut NestState,
    n: &mut Nesting,
    look: &Look,
    (picked, over): (usize, Option<u64>),
    ask: &mut Vec<Ask>,
) {
    if !crate::ui::section(ui, tr("Parts")) {
        return;
    }
    let pal = crate::ui::palette(ui.ctx());
    ui.horizontal_wrapped(|ui| {
        if ui
            .add_enabled(picked > 0, egui::Button::new(tr("Add the picked")))
            .on_disabled_hover_text(tr("Pick the bodies to cut first"))
            .clicked()
        {
            ask.push(Ask::Picked);
        }
        if ui
            .button(tr("Add all shown"))
            .on_hover_text(tr("Every body shown that is a plate or bent sheet; those alike are counted as one part"))
            .clicked()
        {
            ask.push(Ask::All);
        }
        if matches!(st.then, Some(Then::Add(_))) {
            ui.spinner();
        }
    });
    let mut gone = None;
    for (k, r) in n.rows.iter_mut().enumerate() {
        let lit = over == Some(r.body);
        let back = if lit {
            pal.surface_hover
        } else {
            Color32::TRANSPARENT
        };
        let all = egui::Frame::new()
            .fill(back)
            .corner_radius(4.0)
            .inner_margin(egui::Margin::symmetric(4, 3))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    crate::ui::badge(ui, &(k + 1).to_string());
                    let room = vec2(ui.available_width() - 34.0, 18.0);
                    let to_right = egui::Layout::left_to_right(egui::Align::Center);
                    ui.allocate_ui_with_layout(room, to_right, |ui| {
                        ui.add(egui::Label::new(look.name(r.body)).truncate());
                    });
                    if cross(ui, tr("Do not cut it")) {
                        gone = Some(k);
                    }
                });
                match st.outlines.get(&r.body) {
                    Some(Ok(o)) => {
                        ui.label(RichText::new(format!("{} mm", size_text(o.size, o.thick))).small().weak());
                        if let Some(note) = &o.note {
                            ui.label(RichText::new(tr_said(note)).small().color(pal.warn));
                        }
                    }
                    Some(Err(e)) => {
                        ui.label(RichText::new(tr_said(e)).small().color(pal.danger));
                    }
                    None => {
                        ui.label(RichText::new(tr("being laid flat…")).small().weak());
                    }
                }
                ui.horizontal(|ui| {
                    ui.add(
                        egui::DragValue::new(&mut r.count)
                            .speed(0.1)
                            .range(0..=100_000)
                            .suffix(" ×"),
                    )
                    .on_hover_text(tf!("How many are wanted; the project has {}", 1 + r.also.len()));
                    crate::ui::list(ui, &format!("nest-way-{k}"), 104.0)
                        .selected_text(tr(r.turns.name()))
                        .show_ui(ui, |ui| {
                            for w in Way::ALL {
                                ui.selectable_value(&mut r.turns, w, tr(w.name()));
                            }
                        })
                        .response
                        .on_hover_text(tr("How it may be turned on the sheet. A brushed or rolled sheet wants its parts along its grain: not turned, or end for end"));
                    ui.checkbox(&mut r.flips, tr("turn over")).on_hover_text(tr(
                        "It may lie on its other side: for sheets both sides of which look the same",
                    ));
                });
            });
        if all.response.contains_pointer() {
            st.over = Some(r.body);
        }
    }
    if let Some(k) = gone {
        n.rows.remove(k);
    }
    if n.rows.is_empty() {
        ui.weak(tr("No parts yet"));
    }
}

/// The sheets there are.
fn sheets(ui: &mut egui::Ui, st: &NestState, n: &mut Nesting) {
    if !crate::ui::section(ui, tr("Sheets")) {
        return;
    }
    let kinds: Vec<&Outline> = (n.rows.iter())
        .filter_map(|r: &Row| st.outlines.get(&r.body)?.as_ref().ok())
        .collect();
    let mut thick: Vec<f64> = kinds
        .iter()
        .map(|o| (o.thick * 100.0).round() / 100.0)
        .collect();
    thick.sort_by(f64::total_cmp);
    thick.dedup();
    let mut made: Vec<f64> = kinds.iter().map(|o| o.density).collect();
    made.sort_by(f64::total_cmp);
    made.dedup();
    let many = n.sheets.len() > 1;
    let mut gone = None;
    for (k, s) in n.sheets.iter_mut().enumerate() {
        ui.push_id(("nest-sheet", k), |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                for (i, v) in s.size.iter_mut().enumerate() {
                    if i == 1 {
                        ui.weak("×");
                    }
                    ui.add(len(v).speed(5.0).range(1.0..=100_000.0));
                }
                let free = s.count == 0;
                ui.add(
                    egui::DragValue::new(&mut s.count)
                        .speed(0.05)
                        .range(0..=10_000)
                        .custom_formatter(|v, _| match v < 0.5 {
                            true => tr("any number").into(),
                            false => tf!("{} of them", v),
                        }),
                )
                .on_hover_text(match free {
                    true => tr("As many of them as it takes; 1 or more: no more than that"),
                    false => tr("No more of them than that; 0: as many as it takes"),
                });
                if many && cross(ui, tr("Not this size")) {
                    gone = Some(k);
                }
            });
            if thick.len() > 1 || made.len() > 1 || s.thick > 0.0 || s.density > 0.0 {
                ui.horizontal(|ui| {
                    let of = |t: f64| match t > 0.0 {
                        true => tf!("{} mm thick", num(t)),
                        false => tr("any thickness").into(),
                    };
                    crate::ui::list(ui, "thick", 130.0)
                        .selected_text(of(s.thick))
                        .show_ui(ui, |ui| {
                            for t in [0.0].iter().chain(&thick) {
                                ui.selectable_value(&mut s.thick, *t, of(*t));
                            }
                        });
                    let of = |d: f64| match d > 0.0 {
                        true => tr(super::properties::material_name(d)),
                        false => tr("any material"),
                    };
                    crate::ui::list(ui, "made", 130.0)
                        .selected_text(of(s.density))
                        .show_ui(ui, |ui| {
                            for d in [0.0].iter().chain(&made) {
                                ui.selectable_value(&mut s.density, *d, of(*d));
                            }
                        });
                });
            }
        });
    }
    if let Some(k) = gone {
        n.sheets.remove(k);
    }
    ui.horizontal(|ui| {
        ui.menu_button(tr("Another size"), |ui| {
            for s in USUAL {
                let (w, h) = (num(s[0]), num(s[1]));
                if ui.button(format!("{w} × {h}")).clicked() {
                    n.sheets.push(Plate {
                        size: s,
                        count: 0,
                        thick: 0.0,
                        density: 0.0,
                    });
                    ui.close();
                }
            }
        });
        if many {
            ui.label(
                RichText::new(tr("Used in this order: put leftovers first"))
                    .small()
                    .weak(),
            );
        }
    });
}

fn rules(ui: &mut egui::Ui, n: &mut Nesting) {
    if !crate::ui::section(ui, tr("How they lie")) {
        return;
    }
    crate::ui::rows(ui, "nest-rules", |ui| {
        crate::ui::named(ui, tr("Between parts")).on_hover_text(tr(
            "What the cut itself and its lead-ins take goes off this",
        ));
        ui.add(len(&mut n.gap).speed(0.1).range(0.0..=500.0));
        ui.end_row();
        crate::ui::named(ui, tr("Along the edges"));
        ui.add(len(&mut n.margin).speed(0.1).range(0.0..=1000.0));
        ui.end_row();
        crate::ui::named(ui, tr("Everything so many times"));
        ui.add(
            egui::DragValue::new(&mut n.sets)
                .speed(0.05)
                .range(1..=10_000),
        );
        ui.end_row();
        crate::ui::named(ui, tr("Look for better (s)")).on_hover_text(tr(
            "The first layout is there at once; for so long others are tried, and the best is kept",
        ));
        ui.add(
            egui::DragValue::new(&mut n.seconds)
                .speed(0.5)
                .range(0.0..=3600.0),
        );
        ui.end_row();
    });
    ui.checkbox(&mut n.inside, tr("Small parts in the holes of large ones"));
}

/// The line with the buttons; whether to close the window.
fn bottom(
    ui: &mut egui::Ui,
    st: &NestState,
    n: &Nesting,
    shown: Option<&Done>,
    ask: &mut Vec<Ask>,
) -> bool {
    let pal = crate::ui::palette(ui.ctx());
    let mut close = false;
    ui.horizontal(|ui| {
        let busy = matches!(st.then, Some(Then::Lay));
        match &st.run {
            Some(run) => {
                if ui
                    .button(tr("Enough"))
                    .on_hover_text(tr("The best one so far is kept"))
                    .clicked()
                {
                    ask.push(Ask::Stop);
                }
                ui.spinner();
                let past = run.since.elapsed().as_secs_f64().min(run.seconds);
                ui.weak(tf!(
                    "looking for better ones, {} of {} s",
                    past.floor(),
                    num(run.seconds)
                ));
            }
            None => {
                let some = n.rows.iter().any(|r| r.count > 0);
                let text = RichText::new(tr("Lay out")).color(match some {
                    true => pal.accent,
                    false => pal.text_dim,
                });
                if ui
                    .add_enabled(some && !busy, egui::Button::new(text))
                    .clicked()
                {
                    ask.push(Ask::Lay);
                }
                if busy {
                    ui.spinner();
                }
                let sheets = n.done.as_ref().map_or(0, |d| d.sheets.len());
                ui.add_enabled_ui(sheets > 0, |ui| {
                    ui.menu_button(tr("Save the sheets"), |ui| {
                        for (svg, name) in [(false, "DXF…"), (true, "SVG…")] {
                            if ui.button(name).clicked() {
                                ask.push(Ask::Save(None, svg));
                                ui.close();
                            }
                        }
                    });
                    if ui
                        .button(tr("Cutting list…"))
                        .on_hover_text(tr(
                            "A page to print: every sheet drawn, what is on it, and all parts",
                        ))
                        .clicked()
                    {
                        ask.push(Ask::List);
                    }
                });
            }
        }
        close = ui.button(tr("Close")).clicked();
        let found: usize = shown.map_or(0, parts_of);
        if let Some(d) = shown {
            ui.label(tf!("{} parts on {} sheets", found, d.sheets.len()));
            let left: usize = d.left.iter().map(|l| l.1).sum();
            if left > 0 {
                let text = RichText::new(tf!("{} found no place", left)).color(pal.danger);
                let names: Vec<String> = (d.left.iter())
                    .filter_map(|(b, k)| {
                        let at = n.rows.iter().position(|r| r.body == *b)?;
                        Some(tf!("{} of part {}", k, at + 1))
                    })
                    .collect();
                ui.label(text).on_hover_text(names.join("\n"));
            }
            if st.run.is_none() && st.flattening.is_none() && d.of != n.of(&st.outlines) {
                ui.label(
                    RichText::new(tr("Something changed since: lay out again")).color(pal.warn),
                );
            }
        }
        if let Some(s) = &st.said {
            ui.label(RichText::new(s).color(pal.warn));
        }
    });
    close
}

/// A part's outline with few enough points to draw it, and its bends.
fn shape(o: &Outline) -> Shape {
    let fine = (0.0005 * o.size[0].hypot(o.size[1])).max(0.01);
    let loops: Vec<Vec<P>> = (o.loops.iter())
        .map(|l| fewer(l, fine))
        .filter(|l| l.len() >= 3)
        .collect();
    let fill = nurbix_mesh::skeleton::fill(&loops)
        .or_else(|| nurbix_mesh::skeleton::fill(&o.loops))
        .unwrap_or_default();
    let bends = o.curves.iter().filter_map(|(k, c)| match (k, c) {
        (Kind::BendUp | Kind::BendDown, Curve::Line(a, b)) => Some([*a, *b]),
        _ => None,
    });
    Shape {
        fill,
        label: crate::nesting::label(&loops),
        loops,
        bends: bends.collect(),
    }
}

/// The closed outline without the points that lie within `fine` of the line past them.
fn fewer(l: &[P], fine: f64) -> Vec<P> {
    let mut out: Vec<P> = Vec::new();
    let mut from = 0;
    for k in 0..l.len() {
        if k == 0 {
            out.push(l[0]);
            continue;
        }
        // whether everything since the last point kept lies near the line to the next
        let (a, b) = (l[from], l[(k + 1) % l.len()]);
        let d = [b[0] - a[0], b[1] - a[1]];
        let long = d[0].hypot(d[1]).max(1e-12);
        let off = |p: &P| ((p[0] - a[0]) * d[1] - (p[1] - a[1]) * d[0]).abs() / long;
        let back = |p: &P| (p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1] < 0.0;
        if l[from + 1..=k].iter().any(|p| off(p) > fine || back(p)) {
            out.push(l[k]);
            from = k;
        }
    }
    out
}

/// The sheets as they are laid out, one below the other.
fn canvas(
    ui: &mut egui::Ui,
    st: &mut NestState,
    d: &Done,
    n: &Nesting,
    look: &Look,
    over: Option<u64>,
    ask: &mut Vec<Ask>,
) {
    let pal = crate::ui::palette(ui.ctx());
    for r in &n.rows {
        let Some(Ok(o)) = st.outlines.get(&r.body) else {
            continue;
        };
        let of = o.of();
        if st.shapes.get(&r.body).is_none_or(|s| s.0 != of) {
            st.shapes.insert(r.body, (of, Arc::new(shape(o))));
        }
    }
    let settled = st.run.is_none();
    // (the wheel with Ctrl makes them larger)
    if ui.rect_contains_pointer(ui.max_rect()) {
        st.zoom = (st.zoom * ui.input(|i| i.zoom_delta())).clamp(1.0, 12.0);
    }
    let room = ui.available_width() - 16.0;
    egui::ScrollArea::both()
        .id_salt("nest-sheets")
        .auto_shrink(false)
        .show(ui, |ui| {
            for (k, s) in d.sheets.iter().enumerate() {
                ui.set_min_width(room);
                ui.horizontal(|ui| {
                    ui.strong(tf!("Sheet {} of {}", k + 1, d.sheets.len()));
                    ui.label(s.told());
                    if settled {
                        if ui.small_button("DXF…").clicked() {
                            ask.push(Ask::Save(Some(k), false));
                        }
                        if ui
                            .small_button(tr("G-code…"))
                            .on_hover_text(tr(
                                "The program that cuts this sheet, in the 2D cutting window",
                            ))
                            .clicked()
                        {
                            ask.push(Ask::Cut(k));
                        }
                    }
                });
                ui.label(RichText::new(used_line(s)).small().weak());
                // (a small leftover is not drawn as large as a whole sheet)
                let most = d.sheets.iter().map(|s| s.size[0]).fold(1.0, f64::max);
                let scale = f64::from(room * st.zoom) / most.min(2.5 * s.size[0]);
                let size = vec2((s.size[0] * scale) as f32, (s.size[1] * scale) as f32);
                let (rect, resp) = ui.allocate_exact_size(size, Sense::click());
                let hit = sheet(ui, st, s, (rect, scale), (n, look), over);
                let cut = look.cut.filter(|c| c.0 == k);
                if let Some((_, cut)) = cut {
                    toolpaths(ui, cut, rect, scale, s.size[1]);
                }
                if let Some(i) = resp.hovered().then_some(hit).flatten() {
                    let l = &s.parts[i];
                    st.over = Some(l.body);
                    let mut said = look.name(l.body);
                    if let Some(Ok(o)) = st.outlines.get(&l.body) {
                        said += &format!("\n{} mm", size_text(o.size, o.thick));
                    }
                    if l.turn != 0.0 {
                        said += &format!(
                            "\n{}",
                            tf!("turned by {}°", num((l.turn * 100.0).round() / 100.0))
                        );
                    }
                    if l.flipped {
                        said += &format!("\n{}", tr("turned over"));
                    }
                    if resp.clicked() {
                        ask.push(Ask::Pick(l.body));
                    }
                    resp.on_hover_text_at_pointer(said);
                }
                ui.add_space(10.0);
            }
            if d.sheets.is_empty() {
                ui.colored_label(pal.danger, tr("No part found a place on a sheet."));
            }
        });
}

/// One sheet drawn; the part under the pointer.
fn sheet(
    ui: &egui::Ui,
    st: &NestState,
    s: &Used,
    (rect, scale): (Rect, f64),
    (n, look): (&Nesting, &Look),
    over: Option<u64>,
) -> Option<usize> {
    let pal = crate::ui::palette(ui.ctx());
    let painter = ui.painter_at(rect.expand(1.0));
    let high = s.size[1];
    let at = |p: P| {
        pos2(
            rect.left() + (p[0] * scale) as f32,
            rect.top() + ((high - p[1]) * scale) as f32,
        )
    };
    painter.rect_filled(rect, 0.0, pal.canvas);
    // what is left of it, past the last part
    let left = Rect::from_min_max(pos2(at([s.long, 0.0]).x, rect.top()), rect.right_bottom());
    if left.width() > 2.0 {
        painter.rect_filled(left, 0.0, pal.surface);
        let few = |v: f64| num(v.round());
        let text = format!("{} × {}", few(s.size[0] - s.long), few(high));
        let g = painter.layout_no_wrap(text, FontId::proportional(12.0), pal.text_dim);
        if g.size().x + 8.0 < left.width() {
            painter.galley(left.center() - 0.5 * g.size(), g, pal.text_dim);
        }
    }
    let seen = ui.clip_rect();
    let pointer = ui
        .input(|i| i.pointer.hover_pos())
        .filter(|p| rect.contains(*p));
    let pointer = pointer.map(|p| {
        let x = f64::from(p.x - rect.left()) / scale;
        [x, high - f64::from(p.y - rect.top()) / scale]
    });
    let mut hit = None;
    let mut fill = egui::Mesh::default();
    let mut lines: Vec<egui::Shape> = Vec::new();
    let mut names = Vec::new();
    for (i, l) in s.parts.iter().enumerate() {
        let (Some((_, shape)), Some(Ok(o))) = (st.shapes.get(&l.body), st.outlines.get(&l.body))
        else {
            continue;
        };
        let p = l.placed();
        let corners = [[0.0, 0.0], [o.size[0], 0.0], o.size, [0.0, o.size[1]]];
        let lies = Rect::from_points(&corners.map(|c| at(p.point(c))));
        if !lies.intersects(seen) {
            continue;
        }
        if pointer.is_some_and(|q| inside(&shape.loops, p.back(q))) {
            hit = Some(i);
        }
        let lit = over == Some(l.body);
        let colour = look.colour(l.body);
        let soft = colour.gamma_multiply(if lit { 0.8 } else { 0.45 });
        for t in &shape.fill {
            let first = fill.vertices.len() as u32;
            t.iter()
                .for_each(|q| fill.colored_vertex(at(p.point(*q)), soft));
            fill.add_triangle(first, first + 1, first + 2);
        }
        let edge = match lit {
            true => Stroke::new(1.5_f32, pal.accent),
            false => Stroke::new(1.0_f32, colour),
        };
        for l in &shape.loops {
            let pts: Vec<Pos2> = l.iter().map(|q| at(p.point(*q))).collect();
            lines.push(egui::Shape::closed_line(pts, edge));
        }
        for b in &shape.bends {
            let thin = Stroke::new(1.0_f32, pal.text_dim);
            lines.extend(egui::Shape::dashed_line(
                &b.map(|q| at(p.point(q))),
                thin,
                5.0,
                3.0,
            ));
        }
        let (mid, tall) = shape.label;
        let tall = (tall * scale) as f32;
        if let Some(k) = n.rows.iter().position(|r| r.body == l.body) {
            if tall >= 5.0 {
                let mark = if l.flipped { "*" } else { "" };
                let text = format!("{}{mark}", k + 1);
                names.push((at(p.point(mid)), text, tall.clamp(9.0, 15.0)));
            }
        }
    }
    painter.add(fill);
    painter.extend(lines);
    for (at, text, tall) in names {
        let mid = egui::Align2::CENTER_CENTER;
        painter.text(at, mid, text, FontId::proportional(tall), pal.text);
    }
    let kind = egui::StrokeKind::Inside;
    painter.rect_stroke(rect, 0.0, Stroke::new(1.0_f32, pal.text_faint), kind);
    hit
}

/// The cuts planned for a sheet over it, and where each begins.
fn toolpaths(ui: &egui::Ui, cut: &nurbix_mesh::cut2d::Cut2d, rect: Rect, scale: f64, high: f64) {
    let painter = ui.painter_at(rect.expand(1.0));
    let at = |p: &P| {
        pos2(
            rect.left() + (p[0] * scale) as f32,
            rect.top() + ((high - p[1]) * scale) as f32,
        )
    };
    let mut from: Option<Pos2> = None;
    let pal = crate::ui::palette(ui.ctx());
    for c in &cut.contours {
        let start = c.lead_in.first().or(c.path.first());
        let Some(start) = start.map(at) else { continue };
        // the way from the cut before
        if let Some(f) = from {
            let thin = Stroke::new(0.7_f32, pal.text_faint);
            painter.extend(egui::Shape::dashed_line(&[f, start], thin, 3.0, 3.0));
        }
        for (run, wide) in [(&c.lead_in, 1.2_f32), (&c.path, 1.6), (&c.lead_out, 1.2)] {
            let pts: Vec<Pos2> = run.iter().map(at).collect();
            painter.add(egui::Shape::line(pts, Stroke::new(wide, pal.accent)));
        }
        painter.circle_filled(start, 2.0, pal.accent);
        from = c.lead_out.last().or(c.path.last()).map(at);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_outline_is_drawn_with_few_points() {
        let round: Vec<P> = (0..720)
            .map(|k| {
                let a = std::f64::consts::TAU * f64::from(k) / 720.0;
                [50.0 * a.cos(), 50.0 * a.sin()]
            })
            .collect();
        let few = fewer(&round, 0.05);
        assert!((20..100).contains(&few.len()), "{}", few.len());
        let area = |l: &[P]| nurbix_mesh::nest::covers(&[l.to_vec()]);
        assert!((area(&few) / area(&round) - 1.0).abs() < 0.003);
        let square = [
            [0.0, 0.0],
            [5.0, 0.0],
            [10.0, 0.0],
            [10.0, 10.0],
            [0.0, 10.0],
        ];
        assert_eq!(fewer(&square, 0.01).len(), 4);
    }
}
