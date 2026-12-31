//! Create ▸ Gears… (a pair worked out as its numbers change, its strength, and both put in their
//! places so that one turns the other) and Create ▸ Machine element… (bearings, keys, retaining
//! rings, pins and seals, on the picked shaft or in the picked bore with their keyways and
//! grooves).

use super::NurbixApp;
use crate::element::bearing::BearingKind;
use crate::element::insert::{self, held, put, Round};
use crate::element::mesh_of::{Laid, Pair, PairKind};
use crate::element::wear::{carried, Told, Work, STEELS};
use crate::element::{shaft, Bearing, Circlip, Element, Key, Pin, Seal};
use crate::expr::show;
use crate::i18n::{tf, tr, tr_said};
use crate::model::{refresh_cache, Geometry};
use crate::strength::short;
use crate::units::len;
use eframe::egui::{self, DragValue, RichText};
use nurbix_brep::{Frame, Xform};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;

/// The modules of ISO 54 that are usual.
const MODULES: [f64; 17] = [
    0.5, 0.6, 0.8, 1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0,
];

/// The Gears window.
pub(super) struct GearsDialog {
    pair: Pair,
    /// What is worked out, and from what.
    laid: Option<(Pair, Result<Laid, String>)>,
    strength: bool,
    work: Work,
    /// The body they turn on (else their axes).
    on: Option<u64>,
    fixed: bool,
    /// The picked round face's axis, whether the first goes there, and turned how (degrees).
    axis: Option<(Vec3, Vec3)>,
    there: bool,
    turned: f64,
}

/// What the Machine element window makes.
#[derive(Clone, Copy, PartialEq)]
enum What {
    Bearing(BearingKind),
    Key,
    Ring,
    Pin,
    Seal,
}

impl What {
    fn label(self) -> &'static str {
        match self {
            What::Bearing(k) => k.label(),
            What::Key => "Parallel key (DIN 6885)",
            What::Ring => "Retaining ring (DIN 471 / 472)",
            What::Pin => "Dowel pin (ISO 2338)",
            What::Seal => "Shaft seal (DIN 3760)",
        }
    }
}

/// The Machine element window.
pub(super) struct ElementDialog {
    what: What,
    size: String,
    /// A retaining ring for a bore; a seal's three sizes; a key's or a pin's length.
    inside: bool,
    seal: Seal,
    length: f64,
    /// The picked face: its body, its number and what it is.
    on: Option<(u64, usize, Round)>,
    from_there: bool,
    at: f64,
    turned: f64,
    seated: bool,
    keep: bool,
    /// N radially and axially, turns a minute.
    load: [f64; 3],
}

fn row(ui: &mut egui::Ui, label: &str, add: impl FnOnce(&mut egui::Ui)) {
    crate::ui::named(ui, tr(label));
    ui.horizontal_wrapped(add);
    ui.end_row();
}

/// A number of either gear, side by side.
fn two(ui: &mut egui::Ui, v: &mut [f64; 2], make: impl Fn(&mut f64) -> DragValue<'_>) {
    for x in v {
        ui.add(make(x));
    }
}

fn figures(ui: &mut egui::Ui, id: &str, rows: &[(&'static str, String)]) {
    egui::Grid::new(id)
        .num_columns(2)
        .striped(true)
        .show(ui, |ui| {
            for (name, value) in rows {
                ui.label(tr(name));
                ui.label(tr(value));
                ui.end_row();
            }
        });
}

impl NurbixApp {
    pub(super) fn open_gears(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let axis = self.picked_face_axis();
        self.gears = Some(GearsDialog {
            pair: Pair::default(),
            laid: None,
            strength: false,
            work: Work::default(),
            on: None,
            fixed: false,
            there: axis.is_some(),
            axis,
            turned: 0.0,
        });
    }

    pub(super) fn gears_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.gears.take() else {
            return;
        };
        let (mut open, mut insert, mut cancel) = (true, false, false);
        if self.selected_face.is_some() {
            if let Some(a) = self.picked_face_axis() {
                d.there |= d.axis.is_none();
                d.axis = Some(a);
            }
        }
        let bodies: Vec<(u64, String)> = self
            .bodies
            .iter()
            .filter(|b| b.visible && !b.geom.is_curves())
            .map(|b| (b.id, b.name.clone()))
            .collect();
        crate::ui::task_window(tr("Gears"))
            .open(&mut open)
            .show(ctx, |ui| {
                pair_rows(ui, &mut d);
                if d.laid.as_ref().is_none_or(|(p, _)| *p != d.pair) {
                    d.laid = Some((d.pair.clone(), d.pair.laid()));
                }
                ui.separator();
                let laid = d.laid.as_ref().map(|l| &l.1);
                match laid {
                    Some(Ok(l)) => {
                        figures(ui, "gears_out", &l.figures);
                        for n in &l.notes {
                            ui.colored_label(ui.visuals().warn_fg_color, tr_said(n));
                        }
                    }
                    Some(Err(e)) => {
                        ui.colored_label(ui.visuals().error_fg_color, tr_said(e));
                    }
                    None => {}
                }
                if d.pair.kind != PairKind::Rack {
                    ui.checkbox(&mut d.strength, tr("Work out what they bear"));
                    if d.strength {
                        if let Some(Ok(l)) = laid {
                            work_rows(ui, &d.pair, &mut d.work);
                            match carried(&d.pair, l, &d.work) {
                                Ok(t) => told_rows(ui, &t),
                                Err(e) => {
                                    ui.colored_label(ui.visuals().error_fg_color, tr_said(&e));
                                }
                            }
                        }
                    }
                }
                ui.separator();
                egui::Grid::new("gears_where")
                    .num_columns(2)
                    .show(ui, |ui| {
                        if d.axis.is_some() {
                            row(ui, "The first gear", |ui| {
                                ui.radio_value(&mut d.there, true, tr("on the picked axis"));
                                ui.radio_value(&mut d.there, false, tr("at the origin"));
                            });
                        } else {
                            row(ui, "The first gear", |ui| {
                                ui.label(tr("at the origin")).on_hover_text(tr(
                                    "pick a round face with F2 to put it on its axis",
                                ));
                            });
                        }
                        row(ui, "The second turned by", |ui| {
                            ui.add(DragValue::new(&mut d.turned).speed(1.0).suffix("°"));
                        });
                        row(ui, "They turn on", |ui| {
                            let said = match (
                                d.fixed,
                                d.on.and_then(|id| bodies.iter().find(|b| b.0 == id)),
                            ) {
                                (true, _) => tr("nothing (they only stand there)").to_string(),
                                (false, Some(b)) => b.1.clone(),
                                (false, None) => tr("axes of their own").to_string(),
                            };
                            egui::ComboBox::from_id_salt("gears_on")
                                .selected_text(said)
                                .show_ui(ui, |ui| {
                                    if ui
                                        .selectable_label(
                                            !d.fixed && d.on.is_none(),
                                            tr("axes of their own"),
                                        )
                                        .clicked()
                                    {
                                        (d.fixed, d.on) = (false, None);
                                    }
                                    for (id, name) in &bodies {
                                        if ui
                                            .selectable_label(!d.fixed && d.on == Some(*id), name)
                                            .clicked()
                                        {
                                            (d.fixed, d.on) = (false, Some(*id));
                                        }
                                    }
                                    if ui
                                        .selectable_label(
                                            d.fixed,
                                            tr("nothing (they only stand there)"),
                                        )
                                        .clicked()
                                    {
                                        d.fixed = true;
                                    }
                                });
                        });
                    });
                ui.horizontal_wrapped(|ui| {
                    let ready = matches!(laid, Some(Ok(_)));
                    insert = ui
                        .add_enabled(ready, egui::Button::new(tr("Insert")))
                        .clicked();
                    cancel = ui.button(tr("Cancel")).clicked();
                });
            });
        if insert {
            self.insert_gears(&d);
            return;
        }
        if open && !cancel {
            self.gears = Some(d);
        }
    }

    fn insert_gears(&mut self, d: &GearsDialog) {
        let Some((_, Ok(laid))) = &d.laid else {
            return;
        };
        let z = Vec3::new(0.0, 0.0, 1.0);
        let place = match (d.axis, d.there) {
            (Some((p, dir)), true) => Xform::from_frames(
                &Frame::world(),
                &Frame::new(p, dir, crate::model::perp(dir)),
            ),
            _ => Xform::IDENTITY,
        };
        let base = Xform::rotation_about(z, d.turned.to_radians()).then(&place);
        let on = match (
            d.fixed,
            d.on.and_then(|id| self.bodies.iter().find(|b| b.id == id)),
        ) {
            (true, _) => insert::On::Nothing,
            (false, Some(b)) => insert::On::Body(b),
            (false, None) => insert::On::Axes,
        };
        let ids = [0, 1, 2].map(|k| self.next_id + k);
        let new = insert::pair(&d.pair, laid, &base, on, ids);
        self.next_id += 3;
        let before = self.bodies.clone();
        let names = new
            .iter()
            .filter(|b| b.id != ids[2])
            .map(|b| b.name.clone())
            .collect::<Vec<_>>()
            .join(", ");
        self.take_in(new);
        self.selected = Some(ids[0]);
        self.push_undo(before);
        self.status = tf!("Inserted {}", names);
    }

    /// Bodies made elsewhere put into the model, into the component open in place if one is.
    fn take_in(&mut self, new: Vec<crate::model::Body>) {
        for mut b in new {
            b.rev = self.rev();
            b.member = self.bodies.assembly.open.map(crate::assembly::Member::new);
            self.bodies.push(b);
        }
        self.selected_face = None;
        self.selected_edge = None;
        self.upload_pending = true;
    }

    /// The round face picked with F2: its body, its number and what it is.
    fn picked_round(&self) -> Option<(u64, usize, Round)> {
        let (id, f) = self.selected_face?;
        let b = self.bodies.iter().find(|b| b.id == id)?;
        Some((id, f, Round::of(self.cache.get(id)?, f, &b.world_xform())?))
    }

    pub(super) fn open_element(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let mut d = ElementDialog {
            what: What::Bearing(BearingKind::DeepGroove),
            size: "6204".into(),
            inside: false,
            seal: Seal::for_shaft(25.0),
            length: 20.0,
            on: None,
            from_there: false,
            at: 0.0,
            turned: 0.0,
            seated: true,
            keep: true,
            load: [1000.0, 0.0, 1500.0],
        };
        d.pick(self.picked_round());
        self.element = Some(d);
    }

    pub(super) fn element_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.element.take() else {
            return;
        };
        if let Some((id, f)) = self.selected_face {
            if d.on.as_ref().is_none_or(|(i, g, _)| (*i, *g) != (id, f)) {
                refresh_cache(&self.bodies, &mut self.cache);
                if let Some(p) = self.picked_round() {
                    d.pick(Some(p));
                }
            }
        }
        let (mut open, mut insert, mut cancel) = (true, false, false);
        crate::ui::task_window(tr("Machine element"))
            .open(&mut open)
            .show(ctx, |ui| {
                egui::Grid::new("element").num_columns(2).show(ui, |ui| {
                    let was = d.what;
                    row(ui, "Part", |ui| {
                        egui::ComboBox::from_id_salt("element_what")
                            .truncate()
                            .selected_text(tr(d.what.label()))
                            .show_ui(ui, |ui| {
                                let all = BearingKind::ALL.map(What::Bearing).into_iter();
                                for w in all.chain([What::Key, What::Ring, What::Pin, What::Seal]) {
                                    ui.selectable_value(&mut d.what, w, tr(w.label()));
                                }
                            });
                    });
                    if d.what != was {
                        d.fit();
                    }
                    if d.what == What::Ring && d.on.is_none() {
                        row(ui, "For", |ui| {
                            let mut to = d.inside;
                            ui.radio_value(&mut to, false, tr("a shaft"));
                            ui.radio_value(&mut to, true, tr("a bore"));
                            if to != d.inside {
                                d.inside = to;
                                d.fit();
                            }
                        });
                    }
                    if d.what == What::Seal {
                        let s = &mut d.seal;
                        row(ui, "Shaft", |ui| {
                            ui.add(len(&mut s.shaft).speed(0.5).range(1.0..=1000.0));
                        });
                        row(ui, "Outer diameter", |ui| {
                            ui.add(len(&mut s.outer).speed(0.5).range(2.0..=1200.0));
                        });
                        row(ui, "Width", |ui| {
                            ui.add(len(&mut s.width).speed(0.5).range(1.0..=100.0));
                        });
                    } else {
                        let sizes = d.sizes();
                        row(ui, "Size", |ui| {
                            egui::ComboBox::from_id_salt("element_size_new")
                                .selected_text(d.size.clone())
                                .show_ui(ui, |ui| {
                                    for s in sizes {
                                        ui.selectable_value(&mut d.size, s.clone(), s);
                                    }
                                });
                        });
                    }
                    if matches!(d.what, What::Key | What::Pin) {
                        row(ui, "Length", |ui| {
                            ui.add(len(&mut d.length).speed(0.5).range(1.0..=1000.0));
                            if d.what == What::Key {
                                egui::ComboBox::from_id_salt("key_length")
                                    .selected_text(tr("usual"))
                                    .show_ui(ui, |ui| {
                                        for l in shaft::KEY_LENGTHS {
                                            ui.selectable_value(&mut d.length, l, show(l));
                                        }
                                    });
                            }
                        });
                    }
                    if let Some((_, _, r)) = d.on {
                        row(ui, "Where", |ui| {
                            let d_ = show((r.d * 1e4).round() / 1e4);
                            ui.label(if r.hole {
                                tf!("in the picked bore, Ø{}", d_)
                            } else {
                                tf!("on the picked shaft, Ø{}", d_)
                            });
                        });
                        row(ui, "From its end", |ui| {
                            ui.add(len(&mut d.at).speed(0.25));
                        });
                        row(ui, "From the other end", |ui| {
                            ui.checkbox(&mut d.from_there, "");
                        });
                        if d.what == What::Key || d.what == What::Ring {
                            row(ui, "Turned by", |ui| {
                                ui.add(DragValue::new(&mut d.turned).speed(1.0).suffix("°"));
                            });
                            let what = if d.what == What::Key {
                                "Cut its keyway"
                            } else {
                                "Cut its groove"
                            };
                            row(ui, what, |ui| {
                                ui.checkbox(&mut d.seated, "");
                            });
                        }
                        row(ui, "It stays with the body", |ui| {
                            ui.checkbox(&mut d.keep, "");
                        });
                    } else {
                        row(ui, "Where", |ui| {
                            ui.label(tr("at the origin"));
                            ui.weak(tr("(pick a shaft or a bore with F2 to put it there)"));
                        });
                    }
                });
                let made = d.element();
                let mut ready = true;
                match &made {
                    Ok(e) => {
                        ui.label(RichText::new(e.name()).strong());
                        if let (Element::Bearing(b), Some([own, outer, wide])) =
                            (e, bearing_dims(e))
                        {
                            ui.label(tf!("{} × {} × {} mm", show(own), show(outer), show(wide)));
                            life_rows(ui, b, &mut d.load);
                        }
                        if let Some(on) = d.round() {
                            if let Err(e) = put(e, &on, d.at, d.turned, d.seated) {
                                ui.colored_label(ui.visuals().error_fg_color, tr_said(&e));
                                ready = false;
                            }
                        }
                    }
                    Err(e) => {
                        ui.colored_label(ui.visuals().error_fg_color, tr_said(e));
                        ready = false;
                    }
                }
                ui.horizontal_wrapped(|ui| {
                    insert = ui
                        .add_enabled(ready, egui::Button::new(tr("Insert")))
                        .clicked();
                    cancel = ui.button(tr("Cancel")).clicked();
                });
            });
        if insert {
            match self.insert_element(&d) {
                Ok(()) => return,
                Err(e) => self.status = tr_said(&e),
            }
        }
        if open && !cancel {
            self.element = Some(d);
        }
    }

    /// The window's element in its place, its seat cut first, as one undo step.
    fn insert_element(&mut self, d: &ElementDialog) -> Result<(), String> {
        let e = d.element()?;
        let Some((id, _, _)) = d.on else {
            let before = self.bodies.clone();
            let new = held(&e, &Xform::IDENTITY, None, self.next_id);
            self.next_id += 1;
            self.selected = Some(new.id);
            self.status = tf!("Inserted {}", new.name);
            self.take_in(vec![new]);
            self.push_undo(before);
            return Ok(());
        };
        let Some(round) = d.round() else {
            return Ok(());
        };
        let got = put(&e, &round, d.at, d.turned, d.seated)?;
        let before = self.bodies.clone();
        let mut on = id;
        if let Some((tool, at)) = got.cut {
            let r = crate::model::euler_from_matrix(&at.r);
            let t = self.add(Geometry::Element(Box::new(tool)), [at.t.x, at.t.y, at.t.z]);
            if let Some(b) = self.bodies.iter_mut().find(|b| b.id == t) {
                b.rot = r;
            }
            let name = self
                .bodies
                .iter()
                .find(|b| b.id == id)
                .map(|b| b.name.clone());
            if !self.combine(id, t, BoolOp::Subtract) {
                self.bodies = before;
                return Err("the seat could not be cut".into());
            }
            // (the body goes on under its own name)
            on = self.next_id - 1;
            if let (Some(b), Some(name)) = (self.bodies.iter_mut().find(|b| b.id == on), name) {
                b.name = name;
            }
            self.selected = Some(on);
        }
        let mut said = tr("the keyway").to_string();
        if let Some((e, at)) = got.part {
            let anchor = self.bodies.iter().find(|b| b.id == on);
            let to = anchor.filter(|_| d.keep).map(|b| (b, &round));
            let new = held(&e, &at, to, self.next_id);
            self.next_id += 1;
            said = new.name.clone();
            self.selected = Some(new.id);
            self.take_in(vec![new]);
        }
        self.selected_face = None;
        self.upload_pending = true;
        self.push_undo(before);
        self.status = tf!("Inserted {}", said);
        Ok(())
    }
}

fn pair_rows(ui: &mut egui::Ui, d: &mut GearsDialog) {
    let p = &mut d.pair;
    egui::Grid::new("gears").num_columns(2).show(ui, |ui| {
        let was = p.kind;
        row(ui, "Pair", |ui| {
            egui::ComboBox::from_id_salt("gears_kind")
                .selected_text(tr(p.kind.label()))
                .show_ui(ui, |ui| {
                    for k in PairKind::ALL {
                        ui.selectable_value(&mut p.kind, k, tr(k.label()));
                    }
                });
        });
        if p.kind != was {
            // (numbers that suit the new kind)
            let of = |teeth: [f64; 2], width: f64| (teeth, width);
            (p.teeth, p.width) = match p.kind {
                PairKind::Gears => of([20.0, 40.0], 20.0),
                PairKind::Ring => of([20.0, 60.0], 20.0),
                PairKind::Rack => of([20.0, 40.0], 20.0),
                PairKind::Bevel => of([20.0, 40.0], 14.0),
                PairKind::Worm => of([1.0, 40.0], 16.0),
            };
            (p.width, p.diameter) = (0.5 * p.width * p.module, 11.2 * p.module);
            (p.apart, p.shift) = (0.0, None);
        }
        let [a, b] = p.names();
        let label = match p.kind {
            PairKind::Worm => tr("Threads, teeth"),
            _ => tr("Teeth"),
        };
        ui.label(label);
        ui.horizontal(|ui| {
            for (k, name) in [(0, a), (1, b)] {
                let least = if p.kind == PairKind::Worm && k == 0 {
                    1.0
                } else {
                    3.0
                };
                ui.add(
                    DragValue::new(&mut p.teeth[k])
                        .speed(0.1)
                        .range(least..=2000.0)
                        .max_decimals(0),
                )
                .on_hover_text(name);
                p.teeth[k] = p.teeth[k].round();
            }
        });
        ui.end_row();
        row(ui, "Module", |ui| {
            ui.add(
                DragValue::new(&mut p.module)
                    .speed(0.05)
                    .range(0.05..=100.0)
                    .max_decimals(4),
            );
            egui::ComboBox::from_id_salt("gears_module")
                .selected_text(tr("usual"))
                .show_ui(ui, |ui| {
                    for m in MODULES {
                        ui.selectable_value(&mut p.module, m, show(m));
                    }
                });
        });
        row(ui, "Face width", |ui| {
            ui.add(len(&mut p.width).speed(0.2).range(0.1..=5000.0));
        });
        match p.kind {
            PairKind::Gears | PairKind::Ring | PairKind::Rack => {
                row(ui, "Helix angle (°)", |ui| {
                    ui.add(DragValue::new(&mut p.helix).speed(0.25).range(-45.0..=45.0));
                    if p.kind != PairKind::Rack {
                        ui.checkbox(&mut p.double, tr("Herringbone"));
                    }
                });
            }
            PairKind::Bevel => row(ui, "Angle of the axes (°)", |ui| {
                ui.add(
                    DragValue::new(&mut p.between)
                        .speed(0.5)
                        .range(10.0..=170.0),
                );
            }),
            PairKind::Worm => row(ui, "Worm's pitch diameter", |ui| {
                ui.add(len(&mut p.diameter).speed(0.1).range(0.5..=1000.0));
                ui.checkbox(&mut p.left, tr("Left-hand"));
            }),
        }
        if p.kind != PairKind::Bevel {
            row(ui, "Distance of the axes", |ui| {
                let mut given = p.apart > 0.0;
                if ui.checkbox(&mut given, tr("given")).changed() {
                    let now = d
                        .laid
                        .as_ref()
                        .and_then(|l| l.1.as_ref().ok())
                        .map_or(50.0, |l| l.apart);
                    p.apart = if given {
                        (now * 1e3).round() / 1e3
                    } else {
                        0.0
                    };
                }
                if given {
                    ui.add(len(&mut p.apart).speed(0.05).range(0.1..=1e5));
                } else {
                    ui.weak(tr("by the teeth"));
                }
            });
        }
        if p.kind != PairKind::Worm {
            row(ui, "Profile shift", |ui| {
                let mut given = p.shift.is_some();
                if ui.checkbox(&mut given, tr("given")).changed() {
                    let now = d
                        .laid
                        .as_ref()
                        .and_then(|l| l.1.as_ref().ok())
                        .map_or([0.0; 2], |l| l.shift);
                    p.shift = given.then_some(now.map(|x| (x * 1e4).round() / 1e4));
                }
                match &mut p.shift {
                    Some(x) => two(ui, x, |v| {
                        DragValue::new(v)
                            .speed(0.01)
                            .range(-2.0..=2.0)
                            .max_decimals(4)
                    }),
                    None => {
                        ui.weak(tr("chosen"))
                            .on_hover_text(tr("so that no teeth are undercut and both wear alike"));
                    }
                }
            });
        }
        row(ui, "Pressure angle (°)", |ui| {
            ui.add(DragValue::new(&mut p.angle).speed(0.1).range(10.0..=35.0));
        });
        row(ui, "Play of the teeth", |ui| {
            ui.add(len(&mut p.play).speed(0.005).range(0.0..=5.0));
        });
        row(ui, "Bores", |ui| {
            two(ui, &mut p.bore, |v| len(v).speed(0.25).range(0.0..=2000.0))
        });
        row(ui, "Keyways", |ui| {
            ui.checkbox(&mut p.key, "")
                .on_hover_text(tr("after DIN 6885, for the bores"));
        });
    });
}

fn work_rows(ui: &mut egui::Ui, p: &Pair, w: &mut Work) {
    egui::Grid::new("gears_work").num_columns(2).show(ui, |ui| {
        row(ui, "Power", |ui| {
            ui.add(DragValue::new(&mut w.power).speed(0.1).range(1e-6..=1e6).suffix(" kW"));
        });
        row(ui, "Speed of the first", |ui| {
            ui.add(DragValue::new(&mut w.speed).speed(5.0).range(1e-3..=1e6).suffix(" 1/min"));
        });
        if p.kind == PairKind::Worm {
            return;
        }
        row(ui, "Hours", |ui| {
            ui.add(DragValue::new(&mut w.hours).speed(100.0).range(1.0..=1e7));
        });
        for (k, name) in p.names().into_iter().enumerate() {
            ui.label(name);
            // (as wide as the panel has room for)
            egui::ComboBox::from_id_salt(("gears_steel", k)).selected_text(tr(&w.steel[k])).width(150.0).truncate().show_ui(ui, |ui| {
                for s in STEELS {
                    ui.selectable_value(&mut w.steel[k], s.0.to_string(), tr(s.0));
                }
            });
            ui.end_row();
        }
        row(ui, "Shocks (KA)", |ui| {
            ui.add(DragValue::new(&mut w.shocks).speed(0.01).range(1.0..=4.0)).on_hover_text(tr("how much rougher than even the drive runs: 1 even, 1.25 light shocks, 1.75 heavy ones"));
        });
        row(ui, "Uneven bearing (KHβ)", |ui| {
            ui.add(DragValue::new(&mut w.uneven).speed(0.01).range(1.0..=4.0)).on_hover_text(tr("how much more the teeth bear where they bear most, along their width"));
        });
        row(ui, "Quality (ISO 1328)", |ui| {
            ui.add(DragValue::new(&mut w.quality).speed(0.05).range(5.0..=9.0).max_decimals(0));
        });
    });
}

fn told_rows(ui: &mut egui::Ui, t: &Told) {
    figures(ui, "gears_told", &t.figures());
    for n in t.notes() {
        let color = match t.borne() {
            true => ui.visuals().warn_fg_color,
            false => ui.visuals().error_fg_color,
        };
        ui.colored_label(color, tr_said(&n));
    }
}

fn bearing_dims(e: &Element) -> Option<[f64; 3]> {
    match e {
        Element::Bearing(b) => b.dims(),
        _ => None,
    }
}

fn life_rows(ui: &mut egui::Ui, b: &Bearing, load: &mut [f64; 3]) {
    let Some(r) = b.rating() else { return };
    egui::Grid::new("element_life").num_columns(2).show(ui, |ui| {
        row(ui, "Load ratings C, C0", |ui| {
            ui.label(format!("{} / {} kN", short(r.moving / 1000.0), short(r.still / 1000.0)))
                .on_hover_text(tr("worked out after ISO 281 and ISO 76 from the rolling bodies as they are drawn; a maker's catalogue gives its own"));
        });
        row(ui, "Radial and axial load", |ui| {
            ui.add(DragValue::new(&mut load[0]).speed(10.0).range(0.0..=1e8).suffix(" N"));
            ui.add(DragValue::new(&mut load[1]).speed(10.0).range(0.0..=1e8).suffix(" N"));
        });
        row(ui, "Speed", |ui| {
            ui.add(DragValue::new(&mut load[2]).speed(5.0).range(0.1..=1e6).suffix(" 1/min"));
        });
        row(ui, "Life of nine in ten", |ui| match b.hours(load[0], load[1], load[2]) {
            Ok(h) => {
                ui.label(tf!("{} hours", short(h)));
            }
            Err(e) => {
                ui.colored_label(ui.visuals().error_fg_color, tr_said(&e));
            }
        });
    });
}

impl ElementDialog {
    fn round(&self) -> Option<Round> {
        let r = self.on.as_ref()?.2;
        Some(if self.from_there { r.back() } else { r })
    }

    fn pick(&mut self, on: Option<(u64, usize, Round)>) {
        if on.is_some() {
            self.on = on;
            self.fit();
        }
    }

    fn sizes(&self) -> Vec<String> {
        let on = self.on.as_ref().map(|o| o.2);
        match self.what {
            What::Bearing(k) => match on {
                Some(r) => k.fitting(r.d, r.hole),
                None => k.sizes(),
            },
            What::Key => Key::sizes(),
            What::Ring => Circlip::sizes(self.inside),
            What::Pin => Pin::sizes(),
            What::Seal => Vec::new(),
        }
    }

    /// Sizes that suit the picked face, and a length that has room on it.
    fn fit(&mut self) {
        let on = self.on.as_ref().map(|o| o.2);
        let was = self.size.clone();
        if let Some(r) = on {
            self.inside = r.hole;
            self.at = match self.what {
                What::Key => 2.0f64.min(0.1 * r.long),
                _ => 0.0,
            };
        }
        let all = self.sizes();
        let own = on.map(|r| show((r.d * 1e4).round() / 1e4));
        let first = |all: &[String]| all.first().cloned().unwrap_or_default();
        self.size = match (self.what, on) {
            (What::Bearing(_), _) if !all.contains(&was) => {
                all.get(all.len() / 2).cloned().unwrap_or_default()
            }
            (What::Key, Some(r)) => match insert::key_on(&r) {
                Some(Element::Key(k)) => {
                    self.length = k.length;
                    k.size
                }
                _ => first(&all),
            },
            (What::Key, None) if !all.contains(&was) => "8x7".into(),
            (What::Ring | What::Pin, _) => match own.filter(|s| all.contains(s)) {
                Some(s) => s,
                None if all.contains(&was) => was,
                None => all.get(all.len() / 3).cloned().unwrap_or_default(),
            },
            _ => was,
        };
        if let (What::Seal, Some(r)) = (self.what, on.filter(|r| !r.hole)) {
            self.seal = Seal::for_shaft(r.d);
        } else if let (What::Seal, Some(r)) = (self.what, on) {
            self.seal.outer = r.d;
        }
    }

    fn element(&self) -> Result<Element, String> {
        let on = self.on.as_ref().map(|o| o.2);
        Ok(match self.what {
            What::Bearing(kind) => match self.size.is_empty() {
                true => {
                    return Err(format!(
                        "there is no bearing of this kind for {} mm",
                        show(on.map_or(0.0, |r| (r.d * 1e3).round() / 1e3))
                    ))
                }
                false => Element::Bearing(Bearing {
                    kind,
                    size: self.size.clone(),
                }),
            },
            What::Key => Element::Key(Key {
                size: self.size.clone(),
                length: self.length,
            }),
            What::Ring => Element::Circlip(Circlip {
                size: self.size.clone(),
                inside: self.inside,
            }),
            What::Pin => Element::Pin(Pin {
                size: self.size.clone(),
                length: self.length,
            }),
            What::Seal => Element::Seal(self.seal.clone()),
        })
    }
}

/// For screenshots: the windows as `name` asks for them.
impl NurbixApp {
    pub(super) fn elements_demo(&mut self, name: &str) {
        if name.starts_with("element") {
            self.shaft_demo();
            return;
        }
        let kind = match name {
            "gears-ring" => PairKind::Ring,
            "gears-rack" => PairKind::Rack,
            "gears-bevel" => PairKind::Bevel,
            "gears-worm" => PairKind::Worm,
            _ => PairKind::Gears,
        };
        let p = match kind {
            PairKind::Gears => Pair {
                teeth: [18.0, 45.0],
                helix: 15.0,
                bore: [20.0, 30.0],
                key: true,
                ..Default::default()
            },
            PairKind::Ring => Pair {
                kind,
                teeth: [20.0, 60.0],
                bore: [15.0, 0.0],
                ..Default::default()
            },
            PairKind::Rack => Pair {
                kind,
                teeth: [20.0, 24.0],
                bore: [15.0, 0.0],
                ..Default::default()
            },
            PairKind::Bevel => Pair {
                kind,
                teeth: [18.0, 36.0],
                width: 13.0,
                bore: [12.0, 20.0],
                ..Default::default()
            },
            PairKind::Worm => Pair {
                kind,
                teeth: [2.0, 40.0],
                width: 18.0,
                bore: [0.0, 25.0],
                key: true,
                ..Default::default()
            },
        };
        self.open_gears();
        if let Some(d) = &mut self.gears {
            d.strength = name == "gears-strength" || name == "gears";
            d.laid = Some((p.clone(), p.laid()));
            d.pair = p;
        }
        if let Some(d) = self.gears.take() {
            self.insert_gears(&d);
            if matches!(name, "gears" | "gears-strength") {
                self.gears = Some(d);
            }
        }
        self.selected = None;
        self.fit_view();
    }

    /// A shaft with a key, a bearing held by a retaining ring and a seal, and the window open
    /// for the next bearing.
    fn shaft_demo(&mut self) {
        let mut shaft = self.add(Geometry::Cylinder { r: 12.5, h: 130.0 }, [0.0; 3]);
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == shaft) {
            b.rot = [0.0, 90.0, 0.0];
        }
        let picks: [(What, &str, f64, bool); 5] = [
            (What::Key, "8x7", 4.0, false),
            (What::Bearing(BearingKind::DeepGroove), "6205", 50.0, false),
            (What::Ring, "25", 65.0, false),
            (What::Seal, "", 80.0, false),
            (What::Bearing(BearingKind::Tapered), "30205", 8.0, true),
        ];
        for (n, (what, size, at, back)) in picks.into_iter().enumerate() {
            refresh_cache(&self.bodies, &mut self.cache);
            // (the long round face there still is after the cuts)
            let long = self.cache.get(shaft).and_then(|c| {
                let part = c.part.as_ref()?;
                let all = (0..part.faces.len())
                    .filter_map(|f| Some((f, Round::of(c, f, &Xform::IDENTITY)?)));
                all.filter(|(_, r)| (r.d - 25.0).abs() < 1e-6)
                    .max_by(|a, b| a.1.long.total_cmp(&b.1.long))
            });
            let Some((face, _)) = long else { return };
            self.selected_face = Some((shaft, face));
            self.open_element();
            let Some(mut d) = self.element.take() else {
                return;
            };
            (d.what, d.from_there) = (what, back);
            d.fit();
            if what != What::Seal {
                d.size = size.into();
            }
            // (counted from the shaft's end, wherever the face begins)
            let end = if back { 130.0 } else { 0.0 };
            let from = d.round().map_or(0.0, |r| (r.from.x - end).abs());
            d.at = at - from;
            d.length = 36.0;
            if n == 4 {
                self.element = Some(d);
                break;
            }
            if self.insert_element(&d).is_err() {
                return;
            }
            shaft = self
                .bodies
                .iter()
                .rev()
                .find(|b| {
                    b.visible
                        && matches!(b.geom, Geometry::Boolean { .. } | Geometry::Cylinder { .. })
                })
                .map_or(shaft, |b| b.id);
        }
        self.selected = None;
        self.fit_view();
    }
}
