//! Analysis ▸ Tolerance chain…: the window of the project's chains (see [`crate::chain`]) and
//! the links drawn over the model.

use super::NurbixApp;
use crate::chain::{signed, work, Chain, Class, Extra, Link, Own, Source, Spread, Told};
use crate::i18n::{tf, tr, tr_said};
use crate::job::FacePick;
use crate::model::refresh_cache;
use crate::units::len;
use eframe::egui::{self, Color32, Pos2, Rect, RichText};
use nurbix_nurbs::Vec3;

/// What the bodies were when a chain was worked out.
type Stood = Vec<(u64, u64, bool, [f64; 6])>;

/// The window's state.
#[derive(Default)]
pub struct ChainState {
    pub open: bool,
    which: usize,
    told: Option<(Chain, Stood, Result<Told, String>)>,
    /// The chains as the last undo step left them.
    pub rest: Vec<Chain>,
}

enum Do {
    New,
    Delete,
    Save,
    Close,
}

const PLUS: Color32 = Color32::from_rgb(120, 200, 255);
const MINUS: Color32 = Color32::from_rgb(255, 170, 60);

fn colour(l: &Link) -> Color32 {
    if l.value < 0.0 {
        MINUS
    } else {
        PLUS
    }
}

impl NurbixApp {
    pub(super) fn open_chains(&mut self) {
        self.chains.open = true;
        if self.settings.chains.is_empty() {
            self.new_chain();
        }
    }

    fn new_chain(&mut self) {
        let n = self.settings.chains.len() + 1;
        self.settings.chains.push(Chain {
            name: tf!("Chain {}", n),
            ..Default::default()
        });
        self.chains.which = n - 1;
    }

    fn stood(&self) -> Stood {
        let of = |b: &crate::model::Body| {
            let ([x, y, z], [a, c, d]) = (b.pos, b.rot);
            (b.id, b.rev, b.visible, [x, y, z, a, c, d])
        };
        self.bodies.iter().map(of).collect()
    }

    fn picked_chain_face(&self) -> Option<FacePick> {
        let (id, f) = self.selected_face?;
        let part = self.part_of(id)?;
        FacePick::of(id, &part, f)
    }

    pub(super) fn chains_ui(&mut self, ctx: &egui::Context) {
        if !self.chains.open {
            return;
        }
        let which = self
            .chains
            .which
            .min(self.settings.chains.len().saturating_sub(1));
        self.chains.which = which;
        let picked = self.picked_chain_face();
        let mut chain = self.settings.chains.get(which).cloned();
        if let Some(c) = &chain {
            let stood = self.stood();
            let fresh = |t: &(Chain, Stood, _)| t.0 == *c && t.1 == stood;
            if !self.chains.told.as_ref().is_some_and(fresh) {
                refresh_cache(&self.bodies, &mut self.cache);
                let told = work(c, &self.bodies, &self.cache);
                self.chains.told = Some((c.clone(), stood, told));
            }
        }
        let name_of = |id: u64| {
            self.bodies
                .iter()
                .find(|b| b.id == id)
                .map_or("?".to_string(), |b| b.name.clone())
        };
        let names: Vec<String> = self
            .settings
            .chains
            .iter()
            .map(|c| c.name.clone())
            .collect();
        let told = self.chains.told.as_ref().map(|t| &t.2);
        let (mut open, mut ask, mut go) = (true, None, which);
        crate::ui::task_window(tr("Tolerance chain")).open(&mut open).show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                egui::ComboBox::from_id_salt("chains").selected_text(names.get(which).cloned().unwrap_or_default()).show_ui(ui, |ui| {
                    for (k, n) in names.iter().enumerate() {
                        ui.selectable_value(&mut go, k, n);
                    }
                });
                if ui.button(tr("New")).clicked() {
                    ask = Some(Do::New);
                }
                if chain.is_some() && ui.button(tr("Delete")).clicked() {
                    ask = Some(Do::Delete);
                }
            });
            let Some(c) = &mut chain else { return };
            ui.weak(tr("How much the distance between two faces of an assembly varies when every part keeps to its tolerances."));
            egui::Grid::new("chain").num_columns(2).show(ui, |ui| {
                ui.label(tr("Name"));
                ui.text_edit_singleline(&mut c.name);
                ui.end_row();
                for (label, pick) in [("From", &mut c.from), ("To", &mut c.to)] {
                    ui.label(tr(label));
                    ui.vertical(|ui| {
                        let take = ui.add_enabled(picked.is_some(), egui::Button::new(tr("Take the picked face")));
                        if take.on_disabled_hover_text(tr("pick a face with F2")).clicked() {
                            *pick = picked;
                        }
                        match pick {
                            Some(p) => ui.add(egui::Label::new(name_of(p.body)).truncate()),
                            None => ui.weak(tr("(none)")),
                        };
                    });
                    ui.end_row();
                }
                ui.label(tr("Wanted"));
                ui.horizontal(|ui| {
                    let mut on = c.wanted.is_some();
                    if ui.checkbox(&mut on, "").changed() {
                        let now = told.and_then(|t| t.as_ref().ok()).map_or(0.0, |t| (t.value * 1e4).round() / 1e4);
                        c.wanted = on.then_some([now - 0.5, now + 0.5]);
                    }
                    if let Some(w) = &mut c.wanted {
                        ui.add(len(&mut w[0]).speed(0.01));
                        ui.label("…");
                        ui.add(len(&mut w[1]).speed(0.01));
                    }
                });
                ui.end_row();
                ui.label(tr("General tolerances"));
                crate::ui::list(ui, "chain_class", 170.0).selected_text(tr(c.class.label())).show_ui(ui, |ui| {
                    for k in Class::ALL {
                        ui.selectable_value(&mut c.class, k, tr(k.label()));
                    }
                });
                ui.end_row();
                ui.label(tr("Sizes spread"));
                let said = |s: Spread| match s {
                    Spread::Bell => tr("as a bell curve"),
                    Spread::Even => tr("evenly"),
                };
                crate::ui::list(ui, "chain_spread", 170.0).selected_text(said(c.spread)).show_ui(ui, |ui| {
                    for s in [Spread::Bell, Spread::Even] {
                        ui.selectable_value(&mut c.spread, s, said(s));
                    }
                });
                ui.end_row();
            });
            ui.separator();
            match told {
                Some(Ok(t)) => {
                    egui::Grid::new("chain_out").num_columns(2).striped(true).show(ui, |ui| {
                        for (n, v) in t.figures() {
                            ui.label(tr(n));
                            ui.label(RichText::new(v).strong());
                            ui.end_row();
                        }
                    });
                    let holds = t.grow.is_none_or(|g| g[0] >= 1.0);
                    for n in t.notes() {
                        match holds {
                            true => ui.label(tr_said(&n)),
                            false => ui.colored_label(ui.visuals().warn_fg_color, tr_said(&n)),
                        };
                    }
                    ui.add_space(4.0);
                    ui.label(RichText::new(tr("Links")).strong());
                    for (k, l) in t.links.iter().enumerate() {
                        link_row(ui, c, k, l);
                    }
                }
                Some(Err(e)) => {
                    ui.colored_label(ui.visuals().warn_fg_color, tr_said(e));
                }
                None => {}
            }
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("Add a link")).on_hover_text(tr("a length typed: a shim, a clearance, a part that is not drawn")).clicked() {
                    c.extra.push(Extra { name: tr("typed link").into(), value: 0.0, limits: [0.1, -0.1] });
                }
                if !c.around.is_empty() && ui.button(tr("Ways given up: back")).clicked() {
                    c.around.clear();
                }
                if matches!(told, Some(Ok(_))) && ui.button(tr("Save table…")).clicked() {
                    ask = Some(Do::Save);
                }
                if ui.button(tr("Close")).clicked() {
                    ask = Some(Do::Close);
                }
            });
        });
        if let (Some(c), Some(own)) = (chain, self.settings.chains.get_mut(which)) {
            if *own != c {
                *own = c;
                self.dirty = true;
            }
        }
        self.chains.which = go;
        self.chains.open = open;
        match ask {
            Some(Do::New) => self.new_chain(),
            Some(Do::Delete) => {
                self.settings.chains.remove(which);
                self.chains.told = None;
            }
            Some(Do::Save) => {
                let told = self
                    .chains
                    .told
                    .as_ref()
                    .and_then(|t| t.2.as_ref().ok())
                    .map(Told::csv);
                let path = rfd::FileDialog::new()
                    .add_filter("CSV", &["csv"])
                    .set_file_name("chain.csv")
                    .save_file();
                if let (Some(text), Some(path)) = (told, path) {
                    self.status = match std::fs::write(&path, text) {
                        Ok(()) => tf!("Saved {}", path.display()),
                        Err(e) => tf!("Could not save: {}", e),
                    };
                }
            }
            Some(Do::Close) => self.chains.open = false,
            None => {}
        }
    }

    /// The links as arrows over the model, one after another, numbered as in the window.
    pub(super) fn draw_chain(&self, ui: &egui::Ui, rect: Rect) {
        let Some((_, _, Ok(t))) = &self.chains.told else {
            return;
        };
        if !self.chains.open {
            return;
        }
        let painter = ui.painter_at(rect);
        let on = |p: Vec3| {
            let q = (self.camera).project(p, rect.width() as f64, rect.height() as f64)?;
            Some(Pos2::new(
                rect.left() + q[0] as f32,
                rect.top() + q[1] as f32,
            ))
        };
        let font = egui::FontId::proportional(12.0);
        let mut last: Option<Vec3> = None;
        for (k, l) in t.links.iter().enumerate() {
            // (from where the one before it ended)
            if let Some((Some(p), Some(q))) = last.map(|p| (on(p), on(l.at[0]))) {
                painter.add(egui::Shape::dashed_line(
                    &[p, q],
                    egui::Stroke::new(1.0, Color32::GRAY),
                    4.0,
                    4.0,
                ));
            }
            last = Some(l.at[1]);
            let (Some(p), Some(q)) = (on(l.at[0]), on(l.at[1])) else {
                continue;
            };
            let pen = egui::Stroke::new(2.5, colour(l));
            painter.line_segment([p, q], pen);
            let back = (p - q).normalized() * 11.0;
            if (q - p).length() > 1.0 {
                for turn in [0.45, -0.45] {
                    painter.line_segment([q, q + egui::emath::Rot2::from_angle(turn) * back], pen);
                }
            }
            let text = painter.layout_no_wrap(
                format!("{}: {}", k + 1, signed(l.value)),
                font.clone(),
                Color32::WHITE,
            );
            let at = p + (q - p) * 0.5 + egui::vec2(8.0, -0.5 * text.size().y);
            painter.rect_filled(
                Rect::from_min_size(at, text.size()).expand2(egui::vec2(3.0, 1.0)),
                3.0,
                Color32::from_black_alpha(160),
            );
            painter.galley(at, text, Color32::WHITE);
        }
    }

    /// For screenshots: two blocks on a floor beside a post, and the gap between their tops.
    pub(super) fn chain_demo(&mut self) {
        use crate::model::Geometry;
        let mut block = |s: [f64; 3], p: [f64; 3], name: &str| {
            let id = self.add(
                Geometry::Box {
                    sx: s[0],
                    sy: s[1],
                    sz: s[2],
                },
                p,
            );
            if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                b.name = name.into();
            }
            id
        };
        block([90.0, 40.0, 10.0], [0.0; 3], tr("Base"));
        block([35.0, 40.0, 25.0], [0.0, 0.0, 10.0], tr("Block"));
        let top = block([35.0, 40.0, 18.0], [0.0, 0.0, 35.0], tr("Cover"));
        let post = block([20.0, 40.0, 50.0], [65.0, 0.0, 10.0], tr("Post"));
        refresh_cache(&self.bodies, &mut self.cache);
        let face = |app: &NurbixApp, id: u64| {
            let part = app.part_of(id)?;
            let top = (0..part.faces.len()).max_by(|a, b| {
                let z = |k: usize| nurbix_brep::naming::face_middle(&part.faces[k]).z;
                z(*a).total_cmp(&z(*b))
            })?;
            FacePick::of(id, &part, top)
        };
        let (from, to) = (face(self, top), face(self, post));
        self.open_chains();
        if let Some(c) = self.settings.chains.first_mut() {
            (c.from, c.to, c.wanted) = (from, to, Some([6.5, 7.5]));
        }
        self.selected = None;
        self.fit_view();
    }
}

/// One link: its number and body, its length with its tolerance to change, where that comes
/// from and how much of the spread it makes.
fn link_row(ui: &mut egui::Ui, c: &mut Chain, k: usize, l: &Link) {
    ui.separator();
    ui.horizontal(|ui| {
        ui.colored_label(colour(l), RichText::new(format!("{}", k + 1)).strong());
        match l.extra.and_then(|e| c.extra.get_mut(e)) {
            Some(e) => {
                ui.add(egui::TextEdit::singleline(&mut e.name).desired_width(110.0));
            }
            None => {
                ui.add(egui::Label::new(&l.name).truncate());
            }
        }
    });
    let share = (100.0 * l.share).round();
    ui.add(
        egui::ProgressBar::new(l.share as f32)
            .desired_height(5.0)
            .fill(colour(l)),
    )
    .on_hover_text(tf!("{} % of the spread", share));
    ui.horizontal_wrapped(|ui| {
        let mut own = l.own_limits();
        if let Some(e) = l.extra.and_then(|e| c.extra.get_mut(e)) {
            ui.add(len(&mut e.value).speed(0.05));
            ui.add(len(&mut e.limits[0]).speed(0.005).prefix("+"));
            ui.add(len(&mut e.limits[1]).speed(0.005));
        } else if l.source == Source::Play {
            ui.label(format!("±{}", crate::strength::short(own[0])));
        } else {
            ui.label(signed(l.value));
            let mut changed = ui
                .add(len(&mut own[0]).speed(0.005))
                .on_hover_text(tr("the most it may be longer"))
                .changed();
            changed |= ui
                .add(len(&mut own[1]).speed(0.005))
                .on_hover_text(tr("the most it may be shorter (negative)"))
                .changed();
            if let (true, Some([a, b])) = (changed, l.faces) {
                let same = |o: &Own| (o.a, o.b) == (a, b) || (o.a, o.b) == (b, a);
                c.own.retain(|o| !same(o));
                c.own.push(Own { a, b, limits: own });
            }
        }
        ui.weak(tr(l.source.label()));
        match (l.extra, l.faces) {
            (Some(e), _) => {
                if ui
                    .small_button("×")
                    .on_hover_text(tr("Remove the link"))
                    .clicked()
                {
                    c.extra.remove(e);
                }
            }
            (None, Some([a, b])) => {
                if l.source == Source::Typed
                    && ui
                        .small_button(tr("Undo"))
                        .on_hover_text(tr("Take the tolerance typed here away"))
                        .clicked()
                {
                    c.own
                        .retain(|o| (o.a, o.b) != (a, b) && (o.a, o.b) != (b, a));
                }
                if ui
                    .small_button(tr("Other way"))
                    .on_hover_text(tr("Find a way without this link"))
                    .clicked()
                {
                    c.around.push([a, b]);
                }
            }
            _ => {}
        }
    });
}
