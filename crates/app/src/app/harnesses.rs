//! Create ▸ Cable harness: connectors, the bundles between them and the wires in those (see
//! `crate::harness`). Connectors and bundles are clicked in the view, points dragged there; all
//! of it is drawn while the window is open, without a solid being made.

use super::framing::Held;
use super::knobs::{Clicked, Knob, Knobs, Moved, GOLD};
use super::mover::segment_distance;
use super::NurbixApp;
use crate::derived::{Make, Source};
use crate::harness::{
    bundles_csv, colour, read_wires, usual_od, wires_csv, Around, Cover, Doubt, Harness, Laid,
    Line, Look, Made, Plug, Seat, Spot, Wire, COLOURS, WIRES,
};
use crate::i18n::{tf, tr, tr_said};
use crate::model::{refresh_cache, Geometry};
use crate::piping::opening;
use eframe::egui::{self, Color32, Pos2, Rect, Shape, Stroke, Vec2};
use nurbix_brep::piping::Wrong;
use nurbix_brep::EdgeRef;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Tab {
    #[default]
    Plugs,
    Lines,
    Wires,
}

/// What a point in the view stands for.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Of {
    Plug(usize),
    /// A stop of a bundle.
    Spot(usize, usize),
}

/// What all pins of two connectors are joined with.
struct Join {
    plugs: [usize; 2],
    size: f64,
    colour: String,
}

pub(super) struct HarnessDialog {
    from: Vec<Held>,
    what: Harness,
    tab: Tab,
    plug: Option<usize>,
    line: Option<usize>,
    /// Which stop of the line is chosen.
    spot: Option<usize>,
    wire: Option<usize>,
    join: Join,
    edit: Option<u64>,
    tried: Option<(Harness, Vec<(Held, u64)>)>,
    around: Around,
    shown: Result<Laid, Wrong>,
    /// What went wrong reading a file.
    said: String,
    was: Option<Harness>,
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

/// The ways along the axes.
const WAYS: [(&str, [f64; 3]); 6] = [
    ("+X", [1.0, 0.0, 0.0]),
    ("−X", [-1.0, 0.0, 0.0]),
    ("+Y", [0.0, 1.0, 0.0]),
    ("−Y", [0.0, -1.0, 0.0]),
    ("+Z", [0.0, 0.0, 1.0]),
    ("−Z", [0.0, 0.0, -1.0]),
];

/// The colour a wire is drawn in.
fn ink(name: &str) -> Color32 {
    colour(name).map_or(Color32::from_gray(150), |[r, g, b]| {
        Color32::from_rgb(r, g, b)
    })
}

/// A list of the connectors.
fn plug_list(ui: &mut egui::Ui, salt: &str, plugs: &[Plug], k: &mut usize) {
    let name = plugs.get(*k).map_or("?", |p| p.name.as_str());
    crate::ui::list(ui, salt, 76.0)
        .selected_text(name)
        .show_ui(ui, |ui| {
            for (i, p) in plugs.iter().enumerate() {
                ui.selectable_value(k, i, &p.name);
            }
        });
}

/// A list of the sizes of wire and a field for others.
fn size_list(ui: &mut egui::Ui, salt: &str, size: &mut f64) -> bool {
    let was = *size;
    let text = |s: f64| format!("{} mm²", crate::expr::show(s));
    crate::ui::list(ui, salt, 92.0)
        .selected_text(text(*size))
        .show_ui(ui, |ui| {
            for w in &WIRES {
                ui.selectable_value(size, w.0, text(w.0));
            }
        });
    *size != was
}

fn colour_list(ui: &mut egui::Ui, salt: &str, name: &mut String) {
    let chip = |ui: &mut egui::Ui, name: &str| {
        let (r, _) = ui.allocate_exact_size(Vec2::splat(12.0), egui::Sense::hover());
        let rim = Stroke::new(1.0_f32, crate::ui::palette(ui.ctx()).text_faint);
        let inside = egui::StrokeKind::Inside;
        ui.painter().rect(r, 3.0, ink(name), rim, inside);
    };
    chip(ui, name);
    let edit = egui::TextEdit::singleline(name).desired_width(44.0);
    ui.add(edit)
        .on_hover_text(tr("Letters of IEC 60757; of two colors, as RD/BK."));
    ui.push_id(salt, |ui| {
        ui.menu_button("…", |ui| {
            for (c, _) in COLOURS {
                ui.horizontal(|ui| {
                    chip(ui, c);
                    if ui.selectable_label(name == c, c).clicked() {
                        *name = c.into();
                        ui.close();
                    }
                });
            }
        });
    });
}

/// The wires in a list, with what each needs; the one clicked.
pub(super) fn wires_ui(
    ui: &mut egui::Ui,
    h: &Harness,
    laid: Option<&Laid>,
    picked: Option<usize>,
) -> Option<usize> {
    let mut clicked = None;
    egui::Grid::new("harness-wires")
        .num_columns(5)
        .min_col_width(0.0)
        .spacing([8.0, 3.0])
        .striped(true)
        .show(ui, |ui| {
            for (k, w) in h.wires.iter().enumerate() {
                let name = egui::Button::selectable(picked == Some(k), &w.name);
                if ui.add(name).clicked() {
                    clicked = Some(k);
                }
                ui.label(format!("{} → {}", h.pin(&w.ends[0]), h.pin(&w.ends[1])));
                ui.label(crate::expr::show(w.size));
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 4.0;
                    let (r, _) = ui.allocate_exact_size(Vec2::splat(9.0), egui::Sense::hover());
                    let rim = Stroke::new(1.0_f32, crate::ui::palette(ui.ctx()).text_faint);
                    let inside = egui::StrokeKind::Inside;
                    ui.painter().rect(r, 2.0, ink(&w.colour), rim, inside);
                    ui.label(w.colour.to_uppercase());
                });
                let path = laid.and_then(|l| l.paths.get(k));
                match path {
                    Some(Some(p)) => ui.label(crate::units::length(p.cut.round())),
                    Some(None) => {
                        let warn = crate::ui::palette(ui.ctx()).warn;
                        ui.colored_label(warn, "–").on_hover_text(tr(
                            "No bundle leads from one of its connectors to the other.",
                        ))
                    }
                    None => ui.label(""),
                };
                ui.end_row();
            }
        });
    clicked
}

/// What is known of a harness in short: its wires, its thickest bundle.
pub(super) fn sums(h: &Harness, laid: &Laid) -> String {
    let wire: f64 = laid.paths.iter().flatten().map(|p| p.cut).sum();
    let thick = laid.segments.iter().map(|s| s.od).fold(0.0, f64::max);
    let round = |v: f64| crate::units::length((10.0 * v).round() / 10.0);
    tf!(
        "{} wires, {} long together; thickest bundle {}",
        h.wires.len(),
        round(wire),
        round(thick)
    )
}

/// The lists of a harness made, with copies to take along; what was done is said, and whether
/// the board drawing is asked for.
pub(super) fn lists_ui(ui: &mut egui::Ui, h: &Harness, made: &Made) -> (String, bool) {
    let mut said = String::new();
    ui.weak(sums(h, &made.laid));
    let rows: Vec<(usize, [String; 3])> = made.rows.iter().map(|r| (r.count, r.text())).collect();
    super::pipes::list_ui(ui, "harness-parts", &rows);
    let mut board = false;
    ui.horizontal_wrapped(|ui| {
        board = ui.button(tr("Board drawing…")).clicked();
        ui.menu_button(tr("Export CSV…"), |ui| {
            if ui.button(tr("Wire list")).clicked() {
                let text = wires_csv(&h.wire_rows(&made.laid));
                said = super::pipes::save_csv("wires.csv", text).unwrap_or_default();
                ui.close();
            }
            if ui.button(tr("Bundles")).clicked() {
                let text = bundles_csv(h, &made.laid);
                said = super::pipes::save_csv("bundles.csv", text).unwrap_or_default();
                ui.close();
            }
            if ui.button(tr("Parts list")).clicked() {
                let text = crate::piping::list_csv(&rows);
                said = super::pipes::save_csv("harness-parts.csv", text).unwrap_or_default();
                ui.close();
            }
        });
    });
    (said, board)
}

impl NurbixApp {
    pub(super) fn open_harness(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        self.harness = Some(HarnessDialog::new(Vec::new(), Harness::default(), None));
    }

    /// Opens it again on the harness `id`.
    pub(super) fn open_harness_of(&mut self, id: u64) {
        let of = self.bodies.iter().find(|b| b.id == id).map(|b| &b.geom);
        if let Some(Geometry::Linked {
            from,
            make: Make::Harness(h),
        }) = of
        {
            let from = from.iter().map(|s| Held::of(s, &self.bodies)).collect();
            self.harness = Some(HarnessDialog {
                was: Some((**h).clone()),
                ..HarnessDialog::new(from, (**h).clone(), Some(id))
            });
        }
    }

    /// The board drawing of the harness `id`.
    pub(super) fn open_board_of(&mut self, id: u64) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        if let Geometry::Linked {
            from,
            make: Make::Harness(h),
        } = &b.geom
        {
            if let Some(Ok(made)) = h.known(from) {
                self.open_board(b.name.clone(), h.board(&made.laid));
            }
        }
    }

    /// Chooses what the window on a harness shows: 1 the bundles, 2 the wires (demos).
    pub(super) fn harness_tab(&mut self, k: usize) {
        if let Some(d) = &mut self.harness {
            d.tab = [Tab::Plugs, Tab::Lines, Tab::Wires][k.min(2)];
            (d.plug, d.line, d.wire) = (Some(0), Some(0), Some(0));
        }
    }

    /// What the window asks for, as the geometry of a body.
    fn harness_geom(&self, d: &HarnessDialog) -> Result<(Vec<Source>, Harness), String> {
        let to = self.loft_space(d.edit);
        let mut from: Vec<Source> = Vec::new();
        let mut what = d.what.clone();
        // (a line that was only begun is none)
        what.lines.retain(|l| l.spots.len() > 1);
        let mut now: HashMap<usize, usize> = HashMap::new();
        for k in what.sources_mut() {
            let at = match now.get(k) {
                Some(at) => *at,
                None => {
                    let missing = "the body of an opening is missing";
                    let h = (d.from.get(*k)).ok_or(missing)?;
                    let at = self.loft_source(&mut from, h.body, &h.kept, d.edit, to)?;
                    let at = at.ok_or(missing)?;
                    now.insert(*k, at);
                    at
                }
            };
            *k = at;
        }
        Ok((from, what))
    }

    /// Works out what is drawn, where something changed.
    fn try_harness(&self, d: &mut HarnessDialog) {
        let rev = |h: &Held| {
            let b = self.bodies.iter().find(|b| Some(b.id) == h.body);
            (h.clone(), b.map_or(0, |b| b.rev))
        };
        let held: Vec<(Held, u64)> = d.from.iter().map(rev).collect();
        let same = |t: &(Harness, Vec<(Held, u64)>)| t.0 == d.what && t.1 == held;
        if d.tried.as_ref().is_some_and(same) {
            return;
        }
        if d.tried.as_ref().is_none_or(|t| t.1 != held) {
            let to = self.loft_space(d.edit);
            d.around.parts = self.held_parts(&d.from, d.edit);
            let place = |(k, h): (usize, &Held)| {
                let b = self.bodies.iter().find(|b| Some(b.id) == h.body);
                let kept = h.kept.as_ref().map(|s| s.of.xf);
                Some((k, b.map(|b| b.world_xform().then(&to)).or(kept)?))
            };
            d.around.places = d.from.iter().enumerate().filter_map(place).collect();
        }
        d.shown = d.what.lay(&d.around);
        d.tried = Some((d.what.clone(), held));
    }

    pub(super) fn harness_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.harness.take() else {
            return;
        };
        self.try_harness(&mut d);
        let hides = d.shown.is_ok() && d.was.as_ref().is_some_and(|w| *w != d.what);
        self.upload_pending |= hides != d.hides;
        d.hides = hides;
        let (mut open, mut apply, mut cancel, mut board) = (true, false, false, false);
        let names: Vec<String> = (d.from.iter())
            .map(|h| {
                let b = self.bodies.iter().find(|b| Some(b.id) == h.body);
                b.map_or(tr("(deleted body)").to_string(), |b| b.name.clone())
            })
            .collect();
        crate::ui::task_window(tr("Cable harness"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    for (tab, name) in [
                        (Tab::Plugs, "Connectors"),
                        (Tab::Lines, "Bundles"),
                        (Tab::Wires, "Wires"),
                    ] {
                        ui.selectable_value(&mut d.tab, tab, tr(name));
                    }
                });
                ui.add_space(2.0);
                match d.tab {
                    Tab::Plugs => d.plugs_ui(ui, &names),
                    Tab::Lines => d.lines_ui(ui, &names),
                    Tab::Wires => d.wires_ui(ui),
                }
                ui.separator();
                d.told_ui(ui);
                ui.horizontal_wrapped(|ui| {
                    let text = tr(if d.edit.is_some() { "Apply" } else { "Make" });
                    let can = d.shown.is_ok() && !d.what.plugs.is_empty();
                    apply = ui.add_enabled(can, egui::Button::new(text)).clicked();
                    cancel = ui.button(tr("Cancel")).clicked();
                    let laid = d.shown.as_ref().is_ok_and(|l| !l.segments.is_empty());
                    let text = egui::Button::new(tr("Board drawing…"));
                    board = ui.add_enabled(laid, text).clicked();
                });
            });
        if (apply || cancel || !open) && d.hides {
            self.upload_pending = true;
        }
        if board {
            if let Ok(laid) = &d.shown {
                let of = self.bodies.iter().find(|b| Some(b.id) == d.edit);
                let title = of.map_or(tr("Cable harness").to_string(), |b| b.name.clone());
                self.open_board(title, d.what.board(laid));
            }
        }
        if apply {
            self.when_built(move |app| app.apply_harness(d));
        } else if open && !cancel {
            self.harness = Some(d);
        }
    }

    fn apply_harness(&mut self, d: HarnessDialog) {
        let (from, what) = match self.harness_geom(&d) {
            Ok(made) => made,
            Err(e) => {
                self.status = tr_said(&e);
                self.harness = Some(d);
                self.upload_pending = true;
                return;
            }
        };
        let reads: Vec<u64> = from.iter().filter_map(|s| s.body).collect();
        let name = tr("Cable harness");
        self.run_task(name.into(), &reads, move || {
            let made = what.made(&from);
            Box::new(move |app: &mut NurbixApp| match made {
                Ok(made) => {
                    let told = sums(&what, &made.laid);
                    let make = Make::Harness(Box::new(what));
                    app.take_made(Geometry::Linked { from, make }, d.edit, &[]);
                    if let (None, Some(id)) = (d.edit, app.selected) {
                        app.rename(id, format!("{name} {id}"));
                    }
                    app.status = told;
                }
                Err(e) => {
                    app.status = format!("{name}: {}", tr_said(&e));
                    app.harness = Some(d);
                    app.upload_pending = true;
                }
            })
        });
    }

    /// A click in the view beside the points there are: a new connector, or the next stop of a
    /// bundle.
    pub(super) fn harness_click(&mut self, rect: Rect, at: Pos2) -> bool {
        let Some(mut d) = self.harness.take() else {
            return false;
        };
        let to = self.loft_space(d.edit);
        let world = to.inverse();
        match d.tab {
            Tab::Plugs => self.seat_click(&mut d, rect, at),
            Tab::Lines => {
                // a bundle there is already, to branch off it
                let line = d.near_line(at, &|p| self.on_screen(rect, world.point(p)));
                let last = d.line.and_then(|l| d.what.lines.get(l));
                let last = last.and_then(|l| l.spots.last());
                let last = last.and_then(|s| d.place(s)).map(|p| world.point(p));
                let half = 0.5 * d.thick().max(4.0) + 1.0;
                if let Some(p) = line {
                    d.put(Spot::On(a3(p)));
                } else {
                    match self.clicked_place(rect, at, d.edit, half, last) {
                        Some(Clicked::Rim(id, e, part)) => {
                            let k = Held::hold(&mut d.from, id);
                            d.put(Spot::Clip(k, EdgeRef::of(&part.transformed(&to), e)));
                        }
                        Some(Clicked::Point(p)) => d.put(Spot::At(a3(to.point(p)))),
                        None => d.spot = None,
                    }
                }
            }
            Tab::Wires => {}
        }
        self.harness = Some(d);
        true
    }

    /// Seats a new connector where the view was clicked.
    fn seat_click(&self, d: &mut HarnessDialog, rect: Rect, at: Pos2) {
        let to = self.loft_space(d.edit);
        let (o, dir) = self.view_ray(rect, at);
        let free = d.what.plugs.iter().rev().find_map(|p| match p.seat {
            Seat::Free { at, .. } => Some(to.inverse().point(v3(at))),
            _ => None,
        });
        let last = Some(free.unwrap_or(Vec3::ZERO));
        let seat = match self.clicked_place(rect, at, d.edit, 0.0, last) {
            Some(Clicked::Rim(id, e, part)) => {
                let k = Held::hold(&mut d.from, id);
                Seat::Opening(k, EdgeRef::of(&part.transformed(&to), e))
            }
            Some(Clicked::Point(p)) => {
                let hit = crate::model::pick_face(&self.shown_bodies(), &self.cache, o, dir);
                let on = hit
                    .filter(|h| Some(h.0) != d.edit)
                    .and_then(|(id, face, q)| {
                        let part = self.world_part(id)?;
                        let f = part.faces.get(face)?;
                        let (u, v) = f.surface.inverse(q, None);
                        let n = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
                        let b = self.bodies.iter().find(|b| b.id == id)?;
                        let back = b.world_xform().inverse();
                        // (the neat place by it, where that is on the face)
                        let q = if (p - q).dot(n).abs() < 1e-6 { p } else { q };
                        Some((id, back.point(q), back.dir(n)))
                    });
                match on {
                    Some((id, q, n)) => Seat::On {
                        from: Held::hold(&mut d.from, id),
                        at: a3(q),
                        way: a3(n * (1.0 / n.length().max(1e-300))),
                    },
                    None => Seat::Free {
                        at: a3(to.point(p)),
                        way: [0.0, 0.0, 1.0],
                    },
                }
            }
            None => {
                d.plug = None;
                return;
            }
        };
        let name = d.what.free_name();
        // (most often the next is like the last)
        let like = d.plug.and_then(|k| d.what.plugs.get(k)).cloned();
        let plug = match like {
            Some(p) => Plug { name, seat, ..p },
            None => Plug::new(name, 4, seat),
        };
        d.what.plugs.push(plug);
        d.plug = Some(d.what.plugs.len() - 1);
    }

    /// The points in the world: of the connectors, and of the bundles' stops.
    fn harness_knobs(&self, d: &HarnessDialog) -> Vec<(Knob, Of)> {
        let world = self.loft_space(d.edit).inverse();
        let mut out = Vec::new();
        for (k, p) in d.what.plugs.iter().enumerate() {
            let Some(at) = d.seat(k) else { continue };
            let knob = Knob {
                at: world.point(at.0),
                free: d.tab == Tab::Plugs && matches!(p.seat, Seat::Free { .. }),
                own: d.tab == Tab::Plugs,
            };
            out.push((knob, Of::Plug(k)));
        }
        if d.tab != Tab::Lines {
            return out;
        }
        for (i, l) in d.what.lines.iter().enumerate() {
            for (k, s) in l.spots.iter().enumerate() {
                let free = matches!(s, Spot::At(_) | Spot::On(_));
                if matches!(s, Spot::Plug(_)) {
                    continue;
                }
                let Some(at) = d.place(s) else { continue };
                // (on a bundle where that lies now)
                let at = match s {
                    Spot::On(_) => d.on_line(i, at).unwrap_or(at),
                    _ => at,
                };
                let knob = Knob {
                    at: world.point(at),
                    free,
                    own: d.line == Some(i),
                };
                out.push((knob, Of::Spot(i, k)));
            }
        }
        out
    }

    /// The harness the window is open on, whose new shape is drawn in its place.
    pub(super) fn harness_anew(&self) -> Option<u64> {
        self.harness.as_ref().filter(|d| d.hides)?.edit
    }

    pub(super) fn harness_busy(&self) -> bool {
        self.harness.as_ref().is_some_and(|d| d.knobs.busy())
    }

    /// Drags the points; before the view takes the drag for itself.
    pub(super) fn harness_input(&mut self, ui: &egui::Ui, rect: Rect, resp: &egui::Response) {
        let Some(mut d) = self.harness.take() else {
            return;
        };
        let (knobs, of): (Vec<Knob>, Vec<Of>) = self.harness_knobs(&d).into_iter().unzip();
        let chosen = of.iter().position(|k| Some(*k) == d.chosen());
        match self.drag_knobs(&mut d.knobs, &knobs, chosen, ui, rect, resp) {
            Moved::Nothing => {}
            Moved::Chosen(k) => match (of[k], d.tab) {
                // (a click on a connector is a stop of the bundle; a drag begun there is not)
                (Of::Plug(p), Tab::Lines) => {
                    if resp.clicked() {
                        d.put(Spot::Plug(p));
                    }
                }
                (Of::Plug(p), _) => d.plug = Some(p),
                (Of::Spot(l, s), _) => (d.line, d.spot) = (Some(l), Some(s)),
            },
            Moved::To(k, p) => {
                let p = a3(self.loft_space(d.edit).point(p));
                match of[k] {
                    Of::Plug(i) => {
                        if let Some(Seat::Free { at, .. }) =
                            d.what.plugs.get_mut(i).map(|p| &mut p.seat)
                        {
                            *at = p;
                        }
                    }
                    Of::Spot(l, s) => {
                        let spot = (d.what.lines.get_mut(l)).and_then(|l| l.spots.get_mut(s));
                        if let Some(Spot::At(q) | Spot::On(q)) = spot {
                            *q = p;
                        }
                    }
                }
            }
        }
        self.harness = Some(d);
    }

    /// Draws the harness as it will be.
    pub(super) fn draw_harness(&self, ui: &egui::Ui, rect: Rect) {
        let Some(d) = &self.harness else { return };
        let world = self.loft_space(d.edit).inverse();
        let painter = ui.painter_at(rect);
        let pal = crate::ui::palette(ui.ctx());
        let on = |p: Vec3| self.on_screen(rect, world.point(p));
        let band = |line: &[Vec3], wide: f64, color: Color32| {
            let line: Vec<Vec3> = line.iter().map(|p| world.point(*p)).collect();
            self.draw_band(&painter, rect, &line, wide, color);
        };
        let as_it_was = d.edit.is_some() && !d.hides;
        let faint = if as_it_was { 0.4 } else { 1.0 };
        let wire = d.wire.filter(|_| d.tab == Tab::Wires);
        match &d.shown {
            Ok(laid) => {
                let path = wire.and_then(|k| laid.paths.get(k)?.as_ref());
                let through = |k: &usize| path.is_some_and(|p| p.along.contains(k));
                for (k, s) in laid.segments.iter().enumerate() {
                    let own = d.tab == Tab::Lines && d.line == laid.lines.get(s.line).copied();
                    let by = if own { 0.75 } else { 0.5 };
                    band(&laid.line(k), s.od, pal.accent.gamma_multiply(by * faint));
                }
                // (the wire chosen over the bundles it runs in)
                if let Some(w) = wire.and_then(|k| d.what.wires.get(k)) {
                    for k in (0..laid.segments.len()).filter(through) {
                        let wide = (0.5 * laid.segments[k].od).max(w.od);
                        band(&laid.line(k), wide, ink(&w.colour));
                    }
                }
                for (_, _, at) in &laid.tight {
                    if let Some(p) = on(*at) {
                        painter.circle_stroke(p, 12.0, Stroke::new(2.0_f32, pal.warn));
                    }
                }
            }
            Err(w) => {
                for l in &d.what.lines {
                    let pts = l.spots.iter().filter_map(|s| d.place(s).and_then(on));
                    let line = Stroke::new(1.5_f32, pal.text_faint);
                    painter.add(Shape::line(pts.collect(), line));
                }
                if let Some(p) = on(w.at).filter(|_| !w.what.is_empty()) {
                    painter.circle_stroke(p, 12.0, Stroke::new(2.0_f32, pal.danger));
                }
            }
        }
        for (k, p) in d.what.plugs.iter().enumerate() {
            let Some((at, way)) = d.seat(k) else { continue };
            let picked = d.tab == Tab::Plugs && d.plug == Some(k);
            if p.look != Look::Bare {
                let color = if picked { GOLD } else { pal.accent };
                let [wide, high] = p.size();
                let line = [at, at + way * p.long];
                let color = color.gamma_multiply(0.6 * faint);
                band(&line, 0.5 * (wide + high), color);
            }
            if let Some(p2) = on(at) {
                let font = egui::FontId::proportional(13.0);
                let galley = painter.layout_no_wrap(p.name.clone(), font, pal.text);
                let r = Rect::from_min_size(p2 + Vec2::new(10.0, -24.0), galley.size());
                painter.rect_filled(r.expand2(Vec2::new(4.0, 1.0)), 4.0, pal.panel);
                painter.galley(r.min, galley, pal.text);
            }
        }
        let (knobs, of): (Vec<Knob>, Vec<Of>) = self.harness_knobs(d).into_iter().unzip();
        let chosen = of.iter().position(|k| Some(*k) == d.chosen());
        self.draw_knobs(&d.knobs, &knobs, chosen, ui, rect);
    }

    /// Works out the lists of the harness `id` again where they are no longer remembered.
    pub(super) fn count_harness(&mut self, id: u64) {
        let of = self.bodies.iter().find(|b| b.id == id).map(|b| &b.geom);
        let Some(Geometry::Linked {
            from,
            make: Make::Harness(h),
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

impl HarnessDialog {
    fn new(from: Vec<Held>, what: Harness, edit: Option<u64>) -> HarnessDialog {
        HarnessDialog {
            from,
            what,
            tab: Tab::default(),
            plug: None,
            line: None,
            spot: None,
            wire: None,
            join: Join {
                plugs: [0, 1],
                size: 0.5,
                colour: "BK".into(),
            },
            edit,
            tried: None,
            around: Around::default(),
            shown: Err(Wrong {
                what: String::new(),
                at: Vec3::ZERO,
            }),
            said: String::new(),
            was: None,
            hides: false,
            knobs: Knobs::default(),
        }
    }

    /// How thick the line being laid is.
    fn thick(&self) -> f64 {
        let Ok(laid) = &self.shown else { return 0.0 };
        let of = |s: &&crate::harness::Segment| laid.lines.get(s.line).copied() == self.line;
        let own = laid.segments.iter().filter(of).map(|s| s.od);
        own.fold(0.0, f64::max)
    }

    fn chosen(&self) -> Option<Of> {
        match self.tab {
            Tab::Plugs => self.plug.map(Of::Plug),
            Tab::Lines => Some(Of::Spot(self.line?, self.spot?)),
            Tab::Wires => None,
        }
    }

    /// Where a connector sits in the space of the harness, and the way its wires leave.
    fn seat(&self, k: usize) -> Option<(Vec3, Vec3)> {
        // (one alone: others may be missing what they sit on)
        let one = Harness {
            plugs: vec![self.what.plugs.get(k)?.clone()],
            ..Harness::default()
        };
        one.seats(&self.around).ok()?.first().copied()
    }

    /// Where a stop lies in the space of the harness.
    fn place(&self, s: &Spot) -> Option<Vec3> {
        match s {
            Spot::At(p) | Spot::On(p) => Some(v3(*p)),
            Spot::Plug(k) => self.seat(*k).map(|s| s.0),
            Spot::Clip(k, e) => {
                let part = self.around.parts.get(k)?;
                opening(part, e.resolve(part)?).map(|o| o.at)
            }
        }
    }

    /// The place on the bundles before `line` nearest to `p`.
    fn on_line(&self, line: usize, p: Vec3) -> Option<Vec3> {
        let laid = self.shown.as_ref().ok()?;
        let before = laid.rods.iter().zip(&laid.lines).filter(|l| *l.1 < line);
        let all = before.map(|(rod, _)| rod.nearest(p).1);
        all.min_by(|a, b| (*a - p).length().total_cmp(&(*b - p).length()))
    }

    /// The place on a bundle under the pointer that the line being laid can hang on: one of
    /// those before it.
    fn near_line(&self, at: Pos2, on: &dyn Fn(Vec3) -> Option<Pos2>) -> Option<Vec3> {
        let laid = self.shown.as_ref().ok()?;
        let before = match self.open_line() {
            Some(l) => l,
            None => usize::MAX,
        };
        let mut best = (9.0_f32, None);
        for (rod, line) in laid.rods.iter().zip(&laid.lines) {
            if *line >= before {
                continue;
            }
            for w in rod.points.windows(2) {
                let (Some(a), Some(b)) = (on(w[0]), on(w[1])) else {
                    continue;
                };
                let off = segment_distance(at, a, b);
                if off < best.0 {
                    let d = b - a;
                    let t = ((at - a).dot(d) / d.length_sq().max(1e-9)).clamp(0.0, 1.0);
                    best = (off, Some(w[0] + (w[1] - w[0]) * f64::from(t)));
                }
            }
        }
        best.1
    }

    /// The line that goes on with the next click: one not at a connector or a bundle yet.
    fn open_line(&self) -> Option<usize> {
        let k = self.line?;
        let l = self.what.lines.get(k)?;
        let ends = l.spots.len() > 1 && matches!(l.spots.last(), Some(Spot::Plug(_) | Spot::On(_)));
        (!ends).then_some(k)
    }

    /// Puts a stop to the line being laid; where that has its end, a connector or a bundle begins
    /// a new one, and anything else goes into it where it makes it longer by the least.
    fn put(&mut self, spot: Spot) {
        if let Some(k) = self.open_line() {
            let spots = &mut self.what.lines[k].spots;
            if spots.last() != Some(&spot) {
                spots.push(spot);
            }
            self.spot = Some(self.what.lines[k].spots.len() - 1);
            return;
        }
        let begins = matches!(spot, Spot::Plug(_) | Spot::On(_));
        let own = self.line.filter(|k| *k < self.what.lines.len());
        let Some(k) = own.filter(|_| !begins) else {
            self.what.lines.push(Line::new(vec![spot]));
            self.line = Some(self.what.lines.len() - 1);
            self.spot = Some(0);
            return;
        };
        let spots = &self.what.lines[k].spots;
        let at = |s: &Spot| self.place(s).unwrap_or(Vec3::ZERO);
        let all: Vec<Vec3> = spots.iter().map(at).collect();
        // (the body of a clip is not at hand yet: its edge tells where it is)
        let p = match &spot {
            Spot::Clip(_, e) => e.sig.map(|s| v3(s.0)),
            s => self.place(s),
        };
        let more = |i: &usize| {
            let (a, b, p) = (all[*i - 1], all[*i], p.unwrap_or(all[*i]));
            (p - a).length() + (b - p).length() - (b - a).length()
        };
        let best = (1..all.len()).min_by(|a, b| more(a).total_cmp(&more(b)));
        let i = best.unwrap_or(all.len());
        self.what.lines[k].spots.insert(i, spot);
        self.spot = Some(i);
    }

    fn plugs_ui(&mut self, ui: &mut egui::Ui, names: &[String]) {
        let mut out = None;
        let list = egui::ScrollArea::vertical()
            .id_salt("plugs")
            .max_height(150.0);
        list.show(ui, |ui| {
            for (k, p) in self.what.plugs.iter().enumerate() {
                ui.horizontal(|ui| {
                    let picked = self.plug == Some(k);
                    let on = match &p.seat {
                        Seat::Free { .. } => String::new(),
                        Seat::On { from, .. } | Seat::Opening(from, _) => {
                            let name = names.get(*from).map_or("", |n| n.as_str());
                            format!(" · {name}")
                        }
                    };
                    let text = format!("{}  {}{on}", p.name, tf!("{} pins", p.pins));
                    let button = egui::Button::selectable(picked, text).truncate();
                    if ui.add(button).clicked() {
                        self.plug = (!picked).then_some(k);
                    }
                    let tip = tr("Take out");
                    if ui.small_button("×").on_hover_text(tip).clicked() {
                        out = Some(k);
                    }
                });
            }
        });
        if let Some(k) = out {
            let seats: Vec<(Vec3, Vec3)> = (0..self.what.plugs.len())
                .map(|k| self.seat(k).unwrap_or((Vec3::ZERO, Vec3::ZERO)))
                .collect();
            self.what.take_out(k, &seats);
            (self.plug, self.wire, self.join.plugs) = (None, None, [0, 1]);
        }
        ui.weak(tr(
            "Click a face, a round opening or a point for a connector to sit at.",
        ));
        let Some(p) = self.plug.and_then(|k| self.what.plugs.get_mut(k)) else {
            return;
        };
        ui.separator();
        crate::ui::rows(ui, "harness-plug", |ui| {
            ui.label(tr("Name"));
            ui.add(egui::TextEdit::singleline(&mut p.name).desired_width(120.0));
            ui.end_row();
            ui.label(tr("Part number"));
            ui.add(egui::TextEdit::singleline(&mut p.part).desired_width(150.0));
            ui.end_row();
            ui.label(tr("Pin count"));
            ui.horizontal(|ui| {
                ui.add(egui::DragValue::new(&mut p.pins).range(1..=999).speed(0.1));
                ui.label(tr("in rows"));
                let most = p.pins.max(1);
                ui.add(egui::DragValue::new(&mut p.rows).range(1..=most).speed(0.1));
            });
            ui.end_row();
            ui.label(tr("Housing"));
            crate::ui::list(ui, "plug-look", 120.0)
                .selected_text(tr(p.look.name()))
                .show_ui(ui, |ui| {
                    for l in Look::ALL {
                        ui.selectable_value(&mut p.look, l, tr(l.name()));
                    }
                });
            ui.end_row();
            if p.look != Look::Bare {
                super::bends::len_row(ui, "Pitch", &mut p.pitch, 0.1);
                super::bends::len_row(ui, "Length", &mut p.long, 1.0);
                ui.label(tr("Turned (°)"));
                ui.add(egui::DragValue::new(&mut p.turn).range(-360.0..=360.0));
                ui.end_row();
            }
            let seat = match &mut p.seat {
                Seat::Free { at, way } => {
                    ui.label(tr("Position"));
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;
                        for v in at {
                            ui.add(crate::units::len(v).speed(1.0));
                        }
                    });
                    ui.end_row();
                    Some(way)
                }
                Seat::On { way, .. } => Some(way),
                Seat::Opening(..) => None,
            };
            if let Some(way) = seat {
                ui.label(tr("Wires leave"));
                let near = |w: &[f64; 3]| (v3(*w) - v3(*way)).length() < 1e-6;
                let now = WAYS.iter().find(|w| near(&w.1)).map(|w| w.0);
                let text = now.map_or(tr("out of the face"), |n| n);
                crate::ui::list(ui, "plug-way", 120.0)
                    .selected_text(text)
                    .show_ui(ui, |ui| {
                        for (name, w) in WAYS {
                            ui.selectable_value(way, w, name);
                        }
                    });
                ui.end_row();
            }
        });
    }

    fn lines_ui(&mut self, ui: &mut egui::Ui, names: &[String]) {
        ui.horizontal(|ui| {
            let can = self.what.plugs.len() > 1;
            let tip = tr("From the first connector to the one farthest from it, the others branching off. Bundles laid before are replaced.");
            let button = egui::Button::new(tr("Lay from connector to connector"));
            if ui.add_enabled(can, button).on_hover_text(tip).clicked() {
                self.said = match self.what.lay_all(&self.around) {
                    Ok(()) => String::new(),
                    Err(w) => tr_said(&w.what),
                };
                (self.line, self.spot) = (None, None);
            }
        });
        let mut out = None;
        let named = |s: Option<&Spot>| match s {
            Some(Spot::Plug(k)) => self
                .what
                .plugs
                .get(*k)
                .map_or("?".into(), |p| p.name.clone()),
            Some(Spot::On(_)) => tr("bundle").to_string(),
            Some(_) => tr("point").to_string(),
            None => "…".into(),
        };
        let list = egui::ScrollArea::vertical()
            .id_salt("lines")
            .max_height(120.0);
        list.show(ui, |ui| {
            for (k, l) in self.what.lines.iter().enumerate() {
                ui.horizontal(|ui| {
                    let picked = self.line == Some(k);
                    let last = l.spots.last().filter(|_| l.spots.len() > 1);
                    let text = format!("{}: {} → {}", k + 1, named(l.spots.first()), named(last));
                    let button = egui::Button::selectable(picked, text).truncate();
                    if ui.add(button).clicked() {
                        (self.line, self.spot) = ((!picked).then_some(k), None);
                    }
                    let tip = tr("Take out");
                    if ui.small_button("×").on_hover_text(tip).clicked() {
                        out = Some(k);
                    }
                });
            }
        });
        if let Some(k) = out {
            self.what.lines.remove(k);
            (self.line, self.spot) = (None, None);
        }
        ui.weak(match self.open_line() {
            None if self.line.is_some() => tr("Click points or round clips for it to go through, or begin another at a connector or on a bundle."),
            None => tr("Click a connector or a bundle for a new bundle to begin at."),
            Some(_) => tr("Click where it goes on: a point, a round clip, or a connector or a bundle to end at."),
        });
        let found = self.shown.as_ref().ok().and_then(|laid| {
            let k = laid.lines.iter().position(|l| Some(*l) == self.line)?;
            Some(laid.rods[k].length)
        });
        if let Some(l) = self.line.and_then(|k| self.what.lines.get_mut(k)) {
            ui.separator();
            let mut out = None;
            let n = l.spots.len();
            for (k, s) in l.spots.iter_mut().enumerate() {
                if matches!(s, Spot::Plug(_)) {
                    continue;
                }
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 4.0;
                    let picked = self.spot == Some(k);
                    let text = match s {
                        Spot::Clip(b, _) => {
                            let name = names.get(*b).map_or("", |n| n.as_str());
                            tf!("{}: opening of {}", k + 1, name)
                        }
                        Spot::On(_) => tf!("{}: on a bundle", k + 1),
                        _ => format!("{}:", k + 1),
                    };
                    let button = egui::Button::selectable(picked, text).truncate();
                    if ui.add(button).clicked() {
                        self.spot = (!picked).then_some(k);
                    }
                    if let Spot::At(p) = s {
                        for v in p {
                            ui.add(crate::units::len(v).speed(1.0));
                        }
                    }
                    let tip = tr("Take out");
                    let inner = k > 0 && k + 1 < n;
                    if inner && ui.small_button("×").on_hover_text(tip).clicked() {
                        out = Some(k);
                    }
                });
            }
            if let Some(k) = out {
                l.spots.remove(k);
                self.spot = None;
            }
            crate::ui::rows(ui, "harness-line", |ui| {
                ui.label(tr("Length"));
                ui.horizontal(|ui| {
                    let own = l.length.is_some();
                    let tip = tr(
                        "The shortest that is nowhere bent tighter than a bundle this thick may be",
                    );
                    let text = tr("shortest");
                    if (ui.selectable_label(!own, text).on_hover_text(tip)).clicked() {
                        l.length = None;
                    }
                    if ui.selectable_label(own, tr("given")).clicked() && !own {
                        l.length = Some(found.unwrap_or(300.0).ceil());
                    }
                });
                ui.end_row();
                if let Some(v) = &mut l.length {
                    ui.label("");
                    ui.add(crate::units::len(v).speed(1.0).range(1.0..=1e6));
                    ui.end_row();
                }
                ui.label(tr("Covered with"));
                crate::ui::list(ui, "line-cover", 150.0)
                    .selected_text(tr(l.cover.name()))
                    .show_ui(ui, |ui| {
                        for c in Cover::ALL {
                            let picked = l.cover == c;
                            if ui.selectable_label(picked, tr(c.name())).clicked() && !picked {
                                (l.cover, l.thick) = (c, c.usual());
                            }
                        }
                    });
                ui.end_row();
                if l.cover != Cover::Bare {
                    super::bends::len_row(ui, "Thickness", &mut l.thick, 0.0);
                }
            });
        }
        ui.separator();
        crate::ui::rows(ui, "harness-all", |ui| {
            ui.label(tr("Bend radius"));
            ui.horizontal(|ui| {
                let drag = egui::DragValue::new(&mut self.what.bend).speed(0.05);
                ui.add(drag.range(0.1..=100.0));
                ui.label(tr("× bundle"));
            });
            ui.end_row();
            super::bends::len_row(ui, "Straight from connectors", &mut self.what.straight, 0.0);
        });
    }

    fn wires_ui(&mut self, ui: &mut egui::Ui) {
        let n = self.what.plugs.len();
        if n == 0 {
            ui.weak(tr("Wires go from connector to connector: put those first."));
            return;
        }
        for k in &mut self.join.plugs {
            *k = (*k).min(n - 1);
        }
        ui.horizontal(|ui| {
            if ui.button(tr("Add wire")).clicked() {
                // (on the next pins that are free)
                let free = |p: usize| {
                    let taken = |pin: &String| {
                        let on = |w: &Wire| w.ends.iter().any(|e| e.0 == p && e.1 == *pin);
                        self.what.wires.iter().any(on)
                    };
                    let mut pins = (1..).map(|k: usize| k.to_string());
                    pins.find(|p| !taken(p)).unwrap_or_default()
                };
                let [a, b] = self.join.plugs;
                let wire = Wire {
                    name: self.what.wire_name(),
                    ends: [(a, free(a)), (b, free(b))],
                    size: self.join.size,
                    od: usual_od(self.join.size),
                    colour: self.join.colour.clone(),
                };
                self.what.wires.push(wire);
                self.wire = Some(self.what.wires.len() - 1);
            }
            let tip = tr("A wire a line, as a table or a CSV file has them: name, from, to (as X1:3), mm², color. They take the place of the wires there are.");
            if ui.button(tr("Read list…")).on_hover_text(tip).clicked() {
                let asked = rfd::FileDialog::new()
                    .add_filter("CSV", &["csv", "txt", "tsv"])
                    .pick_file();
                if let Some(path) = asked {
                    let text = std::fs::read_to_string(&path).map_err(|e| e.to_string());
                    match text.and_then(|t| read_wires(&t, &self.what.plugs)) {
                        Ok(wires) => {
                            (self.what.wires, self.wire) = (wires, None);
                            self.said = String::new();
                        }
                        Err(e) => self.said = tr_said(&e),
                    }
                }
            }
        });
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 4.0;
            plug_list(ui, "join-a", &self.what.plugs, &mut self.join.plugs[0]);
            ui.label("–");
            plug_list(ui, "join-b", &self.what.plugs, &mut self.join.plugs[1]);
            size_list(ui, "join-size", &mut self.join.size);
        });
        ui.horizontal(|ui| {
            colour_list(ui, "join-colour", &mut self.join.colour);
            let [a, b] = self.join.plugs;
            let tip = tr("A wire from each free pin of the one to the same pin of the other");
            let button = egui::Button::new(tr("Join all pins"));
            if (ui.add_enabled(a != b, button).on_hover_text(tip)).clicked() {
                let (size, colour) = (self.join.size, self.join.colour.clone());
                self.what.join(a, b, size, &colour);
            }
        });
        let laid = self.shown.as_ref().ok();
        let list = egui::ScrollArea::both().id_salt("wires").max_height(230.0);
        let clicked = list.show(ui, |ui| wires_ui(ui, &self.what, laid, self.wire));
        if let Some(k) = clicked.inner {
            self.wire = (self.wire != Some(k)).then_some(k);
        }
        let plugs = std::mem::take(&mut self.what.plugs);
        let mut out = false;
        if let Some(w) = self.wire.and_then(|k| self.what.wires.get_mut(k)) {
            ui.separator();
            crate::ui::rows(ui, "harness-wire", |ui| {
                ui.label(tr("Name"));
                ui.horizontal(|ui| {
                    ui.add(egui::TextEdit::singleline(&mut w.name).desired_width(90.0));
                    out = ui.small_button("×").on_hover_text(tr("Take out")).clicked();
                });
                ui.end_row();
                for (k, name) in ["From", "To"].into_iter().enumerate() {
                    ui.label(tr(name));
                    ui.horizontal(|ui| {
                        plug_list(ui, name, &plugs, &mut w.ends[k].0);
                        let pin = egui::TextEdit::singleline(&mut w.ends[k].1);
                        ui.add(pin.desired_width(36.0))
                            .on_hover_text(tr("Pin of the connector"));
                    });
                    ui.end_row();
                }
                ui.label(tr("Copper"));
                if size_list(ui, "wire-size", &mut w.size) {
                    w.od = usual_od(w.size);
                }
                ui.end_row();
                super::bends::len_row(ui, "Outside diameter", &mut w.od, 0.1);
                ui.label(tr("Color"));
                ui.horizontal(|ui| colour_list(ui, "wire-colour", &mut w.colour));
                ui.end_row();
            });
        }
        self.what.plugs = plugs;
        if let Some(k) = self.wire.filter(|_| out) {
            self.what.wires.remove(k);
            self.wire = None;
        }
        ui.separator();
        crate::ui::rows(ui, "harness-cut", |ui| {
            super::bends::len_row(ui, "Added at each end", &mut self.what.allowance, 0.0);
            ui.label(tr("Added all along (%)"));
            let drag = egui::DragValue::new(&mut self.what.slack).speed(0.1);
            ui.add(drag.range(0.0..=100.0));
            ui.end_row();
        });
    }

    /// What is known of the harness drawn, and what looks wrong.
    fn told_ui(&self, ui: &mut egui::Ui) {
        let pal = crate::ui::palette(ui.ctx());
        if !self.said.is_empty() {
            ui.colored_label(pal.danger, &self.said);
        }
        match &self.shown {
            Ok(laid) => {
                if !laid.segments.is_empty() {
                    ui.weak(sums(&self.what, laid));
                }
                let round = |v: f64| crate::units::length((10.0 * v).round() / 10.0);
                if let Some((k, r, _)) = laid.tight.first() {
                    let allowed = self.what.bend * laid.segments[*k].od;
                    let text = tf!(
                        "Bent to a radius of {}, tighter than the {} it allows.",
                        round(*r),
                        round(allowed)
                    );
                    ui.colored_label(pal.warn, text);
                }
                let loose = laid.paths.iter().filter(|p| p.is_none()).count();
                if loose > 0 && !laid.segments.is_empty() {
                    let text = tf!("{} wires have no bundle to run in.", loose);
                    ui.colored_label(pal.warn, text);
                }
            }
            Err(w) if !w.what.is_empty() => {
                ui.colored_label(pal.danger, tr_said(&w.what));
            }
            Err(_) => {}
        }
        let doubts = self.what.doubts();
        for d in doubts.iter().take(3) {
            let name = |k: usize| self.what.wires.get(k).map_or("", |w| w.name.as_str());
            let text = match d {
                Doubt::NoPin(k, pin) => tf!("{}: there is no pin {}.", name(*k), pin),
                Doubt::Twice(pin) => tf!("Several wires go to {}.", pin),
                Doubt::Itself(k) => tf!("{} goes from a pin to itself.", name(*k)),
            };
            ui.colored_label(pal.warn, text);
        }
        if doubts.len() > 3 {
            ui.colored_label(pal.warn, tf!("and {} more", doubts.len() - 3));
        }
    }
}
