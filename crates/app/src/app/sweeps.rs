//! Create ▸ Sweep along a curve…: a section carried along curves in space, its size, its turn
//! and the dimensions of its sketch by laws; a body that follows them all.

use super::loft::{GuidePick, Led, Pick};
use super::NurbixApp;
use crate::derived::{Carried, Curve, Make, Source, Sweep};
use crate::i18n::{tf, tr};
use crate::law::{dimensions, Driven, Law};
use crate::model::{is_open, refresh_cache, Geometry};
use eframe::egui::{self, Color32, Pos2, Stroke};
use nurbix_brep::{EdgeRef, Xform};

/// What is carried.
#[derive(Clone)]
#[allow(clippy::large_enum_variant)] // (one, in a window)
enum Section {
    None,
    Face(Pick),
    Curves(Vec<GuidePick>),
}

/// How the section is kept from turning: the choices, by the direction kept up.
const HOLDS: [(&str, Option<[f64; 3]>); 4] = [
    ("As little as it can", None),
    ("X stays up", Some([1.0, 0.0, 0.0])),
    ("Y stays up", Some([0.0, 1.0, 0.0])),
    ("Z stays up", Some([0.0, 0.0, 1.0])),
];

/// The Sweep window.
#[derive(Clone)]
pub(super) struct SweepDialog {
    section: Section,
    path: Vec<GuidePick>,
    back: bool,
    up: Option<[f64; 3]>,
    guide: Vec<GuidePick>,
    grows: bool,
    size: Law,
    turn: Law,
    dims: Vec<Driven>,
    edit: Option<u64>,
}

impl SweepDialog {
    fn new() -> SweepDialog {
        SweepDialog {
            section: Section::None,
            path: Vec::new(),
            back: false,
            up: None,
            guide: Vec::new(),
            grows: false,
            size: Law::Constant(1.0),
            turn: Law::Constant(0.0),
            dims: Vec::new(),
            edit: None,
        }
    }
}

/// A law's kind, its values and how it runs. Whether it was changed.
pub(super) fn law_ui(
    ui: &mut egui::Ui,
    id: impl std::hash::Hash + std::fmt::Debug,
    law: &mut Law,
    speed: f64,
) -> bool {
    let before = law.clone();
    ui.push_id(id, |ui| {
        ui.horizontal_wrapped(|ui| {
            let mut kind = law.kind();
            egui::ComboBox::from_id_salt("kind")
                .selected_text(tr(Law::KINDS[kind]))
                .show_ui(ui, |ui| {
                    for (k, name) in Law::KINDS.iter().enumerate() {
                        ui.selectable_value(&mut kind, k, tr(name));
                    }
                });
            if kind != law.kind() {
                *law = law.turned_into(kind);
            }
            let dv = |ui: &mut egui::Ui, v: &mut f64| ui.add(egui::DragValue::new(v).speed(speed));
            match law {
                Law::Constant(v) => {
                    dv(ui, v);
                }
                Law::Linear(a, b) | Law::Smooth(a, b) => {
                    dv(ui, a);
                    ui.label("→");
                    dv(ui, b);
                }
                Law::Formula(f) => {
                    ui.add(egui::TextEdit::singleline(f).desired_width(150.0))
                        .on_hover_text(tr("s is the share of the path run, 0 to 1: 1 + 0.5 * s^2"));
                }
                Law::Through(_) => {}
            }
        });
        if let Law::Through(p) = law {
            let mut away = None;
            let n = p.len();
            for (i, [s, v]) in p.iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    let mut share = *s * 100.0;
                    let at = egui::DragValue::new(&mut share)
                        .speed(0.5)
                        .range(0.0..=100.0);
                    if ui.add(at.suffix(" %")).changed() {
                        *s = share / 100.0;
                    }
                    ui.add(egui::DragValue::new(v).speed(speed));
                    let small = egui::Button::new("×").small();
                    if ui
                        .add_enabled(n > 2, small)
                        .on_hover_text(tr("Remove"))
                        .clicked()
                    {
                        away = Some(i);
                    }
                });
            }
            if let Some(i) = away {
                p.remove(i);
            }
            if ui.small_button(tr("Add a point")).clicked() {
                // in the widest gap
                let gap = |w: &[[f64; 2]]| w[1][0] - w[0][0];
                let widest = (0..p.len() - 1)
                    .max_by(|a, b| gap(&p[*a..a + 2]).total_cmp(&gap(&p[*b..b + 2])));
                let i = widest.unwrap_or(0);
                let mid = 0.5 * (p[i][0] + p[i + 1][0]);
                let v = Law::Through(p.clone()).at(mid).unwrap_or(p[i][1]);
                p.insert(i + 1, [mid, v]);
            }
        }
        if let Err(e) = law.check() {
            ui.colored_label(Color32::from_rgb(230, 110, 60), crate::i18n::tr_said(&e));
        } else if !matches!(law, Law::Constant(_)) {
            graph(ui, law);
        }
    });
    before != *law
}

/// A law drawn small, its least and its largest value beside it.
fn graph(ui: &mut egui::Ui, law: &Law) {
    let values: Vec<f64> = (0..=60)
        .filter_map(|k| law.at(k as f64 / 60.0).ok())
        .collect();
    let (lo, hi) = values
        .iter()
        .fold((f64::MAX, f64::MIN), |(a, b), v| (a.min(*v), b.max(*v)));
    ui.horizontal(|ui| {
        let (r, _) = ui.allocate_exact_size(egui::vec2(150.0, 34.0), egui::Sense::hover());
        let line = ui.visuals().widgets.noninteractive.bg_stroke;
        ui.painter()
            .rect_stroke(r, 3.0, line, egui::StrokeKind::Inside);
        let r = r.shrink(4.0);
        let tall = (hi - lo).max(1e-12);
        let at = |(k, v): (usize, &f64)| {
            let x = k as f32 / (values.len() - 1) as f32;
            let y = if hi - lo < 1e-12 {
                0.5
            } else {
                ((v - lo) / tall) as f32
            };
            Pos2::new(r.left() + x * r.width(), r.bottom() - y * r.height())
        };
        let pts = values.iter().enumerate().map(at).collect();
        let col = ui.visuals().selection.stroke.color;
        ui.painter()
            .add(egui::Shape::line(pts, Stroke::new(1.6, col)));
        ui.weak(format!(
            "{} … {}",
            crate::expr::show(lo),
            crate::expr::show(hi)
        ));
    });
}

/// The curves of a role, with a button that takes those picked for it.
fn role_ui(ui: &mut egui::Ui, title: &str, of: &[GuidePick], picked: usize) -> bool {
    ui.label(tr(title));
    if of.is_empty() {
        ui.weak(tr("(none)"));
    }
    // (many curves of one body are one line)
    let mut names: Vec<(&str, usize)> = Vec::new();
    for g in of {
        match names.last_mut() {
            Some((n, k)) if *n == g.name => *k += 1,
            _ => names.push((&g.name, 1)),
        }
    }
    for (n, k) in names {
        ui.label(if k > 1 {
            format!("{n} × {k}")
        } else {
            n.to_string()
        });
    }
    let hint = tr("Shift+click edges or curves in edge mode (E) to pick them.");
    ui.add_enabled(
        picked > 0,
        egui::Button::new(tf!("Take the {} picked curves", picked)),
    )
    .on_hover_text(hint)
    .on_disabled_hover_text(hint)
    .clicked()
}

impl NurbixApp {
    /// The curves of curve body `id`, all of them.
    fn wires_of(&self, id: u64) -> Vec<GuidePick> {
        let part = self.cache.get(id).and_then(|c| c.part.as_ref());
        let name = self.bodies.iter().find(|b| b.id == id);
        let (Some(part), Some(b)) = (part.filter(|p| p.is_wire()), name) else {
            return Vec::new();
        };
        (0..part.wires.len())
            .map(|i| GuidePick {
                of: Led::Edge {
                    body: Some(id),
                    kept: None,
                    edge: EdgeRef::index(i),
                },
                name: b.name.clone(),
            })
            .collect()
    }

    /// Opens Create ▸ Sweep along a curve…: the picked face (or the flat sketch shown) along
    /// the curves picked, else along the curve bodies selected.
    pub(super) fn open_sweep(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let mut d = SweepDialog::new();
        let sheet = |app: &Self| {
            let flat = |b: &&crate::model::Body| {
                let part = app.cache.get(b.id).and_then(|c| c.part.as_ref());
                b.visible && !b.used && part.is_some_and(|p| p.faces.len() == 1 && is_open(p))
            };
            app.bodies.iter().rfind(flat).map(|b| (b.id, 0))
        };
        let face = self.selected_face.or_else(|| sheet(self));
        if let Some(p) = face.and_then(|(id, f)| self.loft_pick(id, f, &Xform::IDENTITY)) {
            d.section = Section::Face(p);
        }
        d.path = self.picked_guides(&Xform::IDENTITY);
        if d.path.is_empty() {
            for id in self.picked_bodies() {
                d.path.extend(self.wires_of(id));
            }
        }
        self.sweep_dialog = Some(d);
    }

    /// Opens the window on the sweep `id`.
    fn change_sweep(&mut self, id: u64) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let Geometry::Linked {
            from,
            make: Make::Sweep(s),
        } = &b.geom
        else {
            return;
        };
        let wx = b.world_xform();
        let curves = |c: &[Curve]| self.guide_picks(c, from, &wx);
        let section = match &s.section {
            Carried::Face(k, face) => self
                .face_pick(*k, face, from)
                .map_or(Section::None, Section::Face),
            Carried::Curves(c) => Section::Curves(curves(c)),
        };
        self.sweep_dialog = Some(SweepDialog {
            section,
            path: curves(&s.path),
            back: s.back,
            up: s.up,
            guide: curves(&s.guide),
            grows: s.grows,
            size: s.size.clone(),
            turn: s.turn.clone(),
            dims: s.dims.clone(),
            edit: Some(id),
        });
    }

    /// The dimensions of the section's sketch.
    fn section_dims(&self, d: &SweepDialog) -> Vec<(usize, &'static str, f64)> {
        let Section::Face(p) = &d.section else {
            return Vec::new();
        };
        let body = self.bodies.iter().find(|b| Some(b.id) == p.body);
        let geom = body
            .map(|b| &b.geom)
            .or(p.kept.as_ref().map(|k| &k.of.geom));
        match geom {
            Some(Geometry::Sketch { data, .. }) => dimensions(&data.sk),
            _ => Vec::new(),
        }
    }

    pub(super) fn sweep_ui(&mut self, ctx: &egui::Context) {
        if let Some(id) = self.sweep_wanted.take() {
            self.change_sweep(id);
        }
        let Some(mut d) = self.sweep_dialog.take() else {
            return;
        };
        let to = self.loft_space(d.edit);
        let face = self
            .selected_face
            .and_then(|(id, face)| self.loft_pick(id, face, &to))
            .filter(|p| p.body != d.edit);
        let picked = self.curves.len();
        let dims = self.section_dims(&d);
        let (mut open, mut apply, mut cancel) = (true, false, false);
        let (mut take_section, mut take_path, mut take_guide) = (false, false, false);
        crate::ui::task_window(tr("Sweep along a curve"))
            .open(&mut open)
            .show(ctx, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    ui.label(tr("Section carried"));
                    match &d.section {
                        Section::None => ui.weak(tr("(none)")),
                        Section::Face(p) => ui.label(&p.name),
                        Section::Curves(c) => ui.label(tf!("{} curves (a surface)", c.len())),
                    };
                    ui.horizontal_wrapped(|ui| {
                        let hint = tr("a flat face picked in face mode (F2)");
                        let b = egui::Button::new(tr("Take the picked face"));
                        let b = ui.add_enabled(face.is_some(), b);
                        let b = b.on_hover_text(hint).on_disabled_hover_text(hint);
                        if let (true, Some(p)) = (b.clicked(), &face) {
                            d.section = Section::Face(p.clone());
                            d.dims.clear();
                        }
                        let b = egui::Button::new(tf!("Take the {} picked curves", picked));
                        take_section = ui.add_enabled(picked > 0, b).clicked();
                    });
                    ui.separator();
                    take_path = role_ui(ui, "Path (one smooth run of curves)", &d.path, picked);
                    ui.checkbox(&mut d.back, tr("From the other end"));
                    ui.separator();
                    ui.label(tr("Turning with the path"));
                    let hold = HOLDS.iter().find(|h| h.1 == d.up);
                    ui.add_enabled_ui(d.guide.is_empty(), |ui| {
                        egui::ComboBox::from_id_salt("sweep-hold")
                            .selected_text(tr(hold.map_or("another", |h| h.0)))
                            .show_ui(ui, |ui| {
                                for (name, up) in HOLDS {
                                    ui.selectable_value(&mut d.up, up, tr(name));
                                }
                            });
                    });
                    take_guide = role_ui(ui, "Guide the section looks at", &d.guide, picked);
                    if !d.guide.is_empty() {
                        ui.checkbox(&mut d.grows, tr("Grows with the guide's distance"));
                        if ui.small_button(tr("Without a guide")).clicked() {
                            d.guide.clear();
                        }
                    }
                    ui.separator();
                    ui.label(tr("Size"));
                    law_ui(ui, "size", &mut d.size, 0.01);
                    ui.label(tr("Turn (°)"));
                    law_ui(ui, "turn", &mut d.turn, 1.0);
                    if !dims.is_empty() {
                        ui.separator();
                        ui.label(tr("Dimensions of the section by a law"));
                        for (at, what, v) in &dims {
                            let i = d.dims.iter().position(|x| x.at == *at);
                            let mut on = i.is_some();
                            let value = crate::expr::show(*v);
                            let text = format!("{} {value}", tr(what));
                            if ui.checkbox(&mut on, text).changed() {
                                match i {
                                    Some(i) => {
                                        d.dims.remove(i);
                                    }
                                    None => d.dims.push(Driven {
                                        at: *at,
                                        what: what.to_string(),
                                        law: Law::Linear(*v, *v),
                                    }),
                                }
                            }
                            if let Some(x) = d.dims.iter_mut().find(|x| x.at == *at) {
                                law_ui(ui, ("dim", at), &mut x.law, 0.1);
                            }
                        }
                    }
                    ui.separator();
                    ui.horizontal_wrapped(|ui| {
                        let ready = !matches!(d.section, Section::None) && !d.path.is_empty();
                        let text = tr(if d.edit.is_some() { "Apply" } else { "Sweep" });
                        apply = ui.add_enabled(ready, egui::Button::new(text)).clicked();
                        cancel = ui.button(tr("Cancel")).clicked();
                    });
                });
            });
        if take_section {
            d.section = Section::Curves(self.picked_guides(&to));
            d.dims.clear();
        } else if take_path {
            d.path = self.picked_guides(&to);
        } else if take_guide {
            d.guide = self.picked_guides(&to);
        }
        if apply {
            self.when_built(move |app| app.apply_sweep(d));
        } else if open && !cancel {
            self.sweep_dialog = Some(d);
        }
    }

    pub(super) fn apply_sweep(&mut self, d: SweepDialog) {
        let to = self.loft_space(d.edit);
        let mut from: Vec<Source> = Vec::new();
        let made = (|| -> Result<Make, String> {
            let gone = || tr("(deleted body)").to_string();
            let section = match &d.section {
                Section::None => return Err(gone()),
                Section::Face(p) => {
                    let k = self.loft_source(&mut from, p.body, &p.kept, d.edit, to)?;
                    Carried::Face(k.ok_or_else(gone)?, p.face)
                }
                Section::Curves(c) => Carried::Curves(self.led_curves(&mut from, c, d.edit, to)?),
            };
            Ok(Make::Sweep(Box::new(Sweep {
                section,
                path: self.led_curves(&mut from, &d.path, d.edit, to)?,
                back: d.back,
                up: d.up,
                guide: self.led_curves(&mut from, &d.guide, d.edit, to)?,
                grows: d.grows,
                size: d.size.clone(),
                turn: d.turn.clone(),
                dims: d.dims.clone(),
            })))
        })();
        let make = match made {
            Ok(m) => m,
            Err(e) => {
                self.status = e;
                self.sweep_dialog = Some(d);
                return;
            }
        };
        let reads: Vec<u64> = from.iter().filter_map(|s| s.body).chain(d.edit).collect();
        self.run_task(tr("Sweep").into(), &reads, move || {
            let made = make.part(&from);
            Box::new(move |app: &mut NurbixApp| match made {
                Ok(_) => app.sweep_take(Geometry::Linked { from, make }, &d),
                Err(e) => {
                    app.status = tf!("Sweep: {}", crate::i18n::tr_said(&e));
                    app.sweep_dialog = Some(d);
                }
            })
        });
    }

    fn sweep_take(&mut self, geom: Geometry, d: &SweepDialog) {
        let sheets = match &d.section {
            Section::Face(p) => p.body.into_iter().collect(),
            _ => Vec::new(),
        };
        self.take_made(geom, d.edit, &sheets);
        self.status = tr("Sweep made").into();
    }

    /// `--demo sweep-along`, `sweep-along-ui`: a handle whose section grows wider in its middle, along a
    /// spline, and a spring-like strip that turns as it goes.
    pub(super) fn demo_along(&mut self, open: bool) {
        use crate::derived::Wires;
        use crate::sketch::{SketchData, SketchOp, SketchPlane};
        use nurbix_solver::Constraint as K;
        use std::sync::Arc;
        let spline = |app: &mut Self, points: Vec<[f64; 3]>, ends| {
            let (from, closed) = (Vec::new(), false);
            let make = Make::Wires(Wires::Through {
                points,
                closed,
                ends,
            });
            app.add(Geometry::Linked { from, make }, [0.0; 3])
        };
        let up = Some([0.0, 0.0, 1.0]);
        let path = vec![
            [0.0, 0.0, 0.0],
            [12.0, 0.0, 42.0],
            [60.0, 0.0, 62.0],
            [108.0, 0.0, 42.0],
            [120.0, 0.0, 0.0],
        ];
        let handle = spline(self, path, [up, Some([0.0, 0.0, -1.0])]);
        // the handle's section: a slot of a given width and height
        let mut s = SketchData::new(SketchPlane::Xy);
        let _ = crate::sketch::add_slot(&mut s.sk, [0.0, -5.0], [0.0, 5.0], 5.0);
        s.sk.add_constraint(K::Fixed(nurbix_solver::Pt(0), [0.0, -5.0]));
        let _ = s.sk.solve();
        let (data, op) = (Arc::new(s), SketchOp::Flat);
        let slot = self.add(Geometry::Sketch { data, op }, [0.0; 3]);
        let wave: Vec<[f64; 3]> = (0..=8)
            .map(|k| {
                let a = 0.7 * k as f64;
                [
                    15.0 * k as f64,
                    -62.0 + 12.0 * a.sin(),
                    20.0 + 12.0 * a.cos(),
                ]
            })
            .collect();
        let line = spline(self, wave, [None; 2]);
        refresh_cache(&self.bodies, &mut self.cache);
        let face = |app: &Self, id: u64| app.loft_pick(id, 0, &Xform::IDENTITY);
        let mut d = SweepDialog::new();
        d.section = face(self, slot).map_or(Section::None, Section::Face);
        d.path = self.wires_of(handle);
        d.dims = self
            .section_dims(&d)
            .into_iter()
            .filter(|(_, what, _)| *what == "Radius")
            .take(2)
            .map(|(at, what, v)| Driven {
                at,
                what: what.into(),
                law: Law::Through(vec![[0.0, v], [0.5, 1.7 * v], [1.0, v]]),
            })
            .collect();
        if d.dims.is_empty() {
            d.size = Law::Through(vec![[0.0, 1.0], [0.5, 1.6], [1.0, 1.0]]);
        }
        self.apply_sweep(d);
        let made = self.selected;
        // the strip: a line that turns three times
        let make = Make::Wires(Wires::Through {
            points: vec![[0.0, -70.0, 32.0], [0.0, -54.0, 32.0]],
            closed: false,
            ends: [None; 2],
        });
        let from = Vec::new();
        let edge = self.add(Geometry::Linked { from, make }, [0.0; 3]);
        refresh_cache(&self.bodies, &mut self.cache);
        let mut d = SweepDialog::new();
        d.section = Section::Curves(self.wires_of(edge));
        d.path = self.wires_of(line);
        d.turn = Law::Linear(0.0, 540.0);
        self.apply_sweep(d);
        for b in self.bodies.iter_mut() {
            b.visible &= !b.geom.is_curves();
        }
        refresh_cache(&self.bodies, &mut self.cache);
        self.camera.set_view(-55.0, 25.0);
        self.fit_view();
        self.selected = made;
        self.sweep_wanted = made.filter(|_| open);
    }
}
