//! Create ▸ Frames ▸ Cutting plan…: what all frames of the project are cut from, and which
//! pieces are sawn from which bar (see `crate::cutting`).

use super::NurbixApp;
use crate::cutting::{plan_csv, plans, Piece, Planned, Stock};
use crate::derived::Make;
use crate::i18n::{tf, tr};
use crate::model::Geometry;
use crate::units::{len, length};
use eframe::egui::{self, pos2, vec2, FontId, Rect, RichText, Sense, Stroke, StrokeKind};
use std::sync::mpsc::{channel, Receiver, TryRecvError};

type Asked = (Vec<Piece>, Stock);

pub(super) struct CutDialog {
    /// How many times all of it is built.
    sets: usize,
    /// What was worked out, and of what.
    made: Option<(Asked, Vec<Planned>)>,
    busy: Option<(Asked, Receiver<Vec<Planned>>)>,
}

impl NurbixApp {
    pub(super) fn open_cutting(&mut self) {
        self.cutting = Some(CutDialog {
            sets: 1,
            made: None,
            busy: None,
        });
    }

    /// The pieces of every frame shown, as far as they are worked out; whether all are.
    fn frame_pieces(&self) -> (Vec<Piece>, usize, bool) {
        let (mut out, mut frames, mut all) = (Vec::new(), 0, true);
        for b in self.bodies.iter().filter(|b| b.visible) {
            let Geometry::Linked {
                from,
                make: Make::Frame(f),
            } = &b.geom
            else {
                continue;
            };
            match f.known(from) {
                Some(Ok(made)) => {
                    frames += 1;
                    out.extend(Piece::of(&made.rows, b.world_xform().s));
                }
                Some(Err(_)) => {}
                None => all = false,
            }
        }
        (out, frames, all)
    }

    pub(super) fn cutting_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.cutting.take() else {
            return;
        };
        let (mut pieces, frames, all) = self.frame_pieces();
        pieces.iter_mut().for_each(|p| p.count *= d.sets);
        let asked: Asked = (pieces, self.settings.stock.clone());
        if let Some((of, rx)) = &d.busy {
            match rx.try_recv() {
                Ok(p) => {
                    d.made = Some((of.clone(), p));
                    d.busy = None;
                }
                Err(TryRecvError::Empty) => {
                    ctx.request_repaint_after(std::time::Duration::from_millis(60));
                }
                Err(TryRecvError::Disconnected) => d.busy = None,
            }
        }
        if d.busy.is_none() && d.made.as_ref().is_none_or(|m| m.0 != asked) {
            let (tx, rx) = channel();
            let of = asked.clone();
            let work = move || drop(tx.send(plans(&of.0, &of.1)));
            match self.work.inline {
                true => work(),
                false => drop(std::thread::spawn(work)),
            }
            d.busy = Some((asked.clone(), rx));
            ctx.request_repaint();
        }
        let (mut open, mut again) = (true, false);
        let mut said = None;
        let mut stock = asked.1.clone();
        crate::ui::task_window(tr("Cutting plan"))
            .open(&mut open)
            .show(ctx, |ui| {
                if frames == 0 && all {
                    ui.weak(tr("There is no frame of members shown."));
                    return;
                }
                stock_ui(ui, &mut stock);
                ui.horizontal(|ui| {
                    ui.label(tr("Built so many times"));
                    ui.add(
                        egui::DragValue::new(&mut d.sets)
                            .speed(0.05)
                            .range(1..=10_000),
                    );
                });
                if !all {
                    ui.horizontal_wrapped(|ui| {
                        ui.weak(tr("Not all frames are worked out yet."));
                        again = ui.button(tr("Work it out")).clicked();
                    });
                }
                if d.busy.is_some() {
                    ui.spinner();
                }
                let Some((_, made)) = &d.made else { return };
                for p in made {
                    section_ui(ui, p);
                }
                ui.horizontal_wrapped(|ui| {
                    if ui.button(tr("Copy")).clicked() {
                        ui.ctx().copy_text(plan_csv(made));
                        said = Some(tr("The cutting plan is copied").to_string());
                    }
                    if ui.button(tr("Export CSV…")).clicked() {
                        let ask = rfd::FileDialog::new()
                            .add_filter("CSV", &["csv"])
                            .set_file_name("cutting-plan.csv");
                        if let Some(path) = ask.save_file() {
                            said = Some(match std::fs::write(&path, plan_csv(made)) {
                                Ok(()) => tf!("Wrote {}", path.display()),
                                Err(e) => tf!("Could not write {}: {}", path.display(), e),
                            });
                        }
                    }
                });
            });
        if stock != self.settings.stock {
            self.settings.stock = stock;
            self.dirty = true;
        }
        if let Some(s) = said {
            self.status = s;
        }
        if again {
            let next = self.bodies.iter().find(|b| {
                b.visible
                    && matches!(&b.geom, Geometry::Linked { from, make: Make::Frame(f) }
                        if f.known(from).is_none())
            });
            if let Some(id) = next.map(|b| b.id) {
                self.count_members(id);
            }
        }
        if open {
            self.cutting = Some(d);
        }
    }
}

/// The bars there are: their lengths, what a cut takes and what is cut off first.
fn stock_ui(ui: &mut egui::Ui, stock: &mut Stock) {
    ui.label(tr("Bars come in lengths of"));
    let mut gone = None;
    ui.horizontal_wrapped(|ui| {
        let many = stock.lengths.len() > 1;
        for (k, l) in stock.lengths.iter_mut().enumerate() {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 2.0;
                ui.add(len(l).speed(50.0).range(1.0..=1e6));
                if many && ui.small_button("×").clicked() {
                    gone = Some(k);
                }
            });
        }
        if ui
            .small_button("+")
            .on_hover_text(tr("Another length"))
            .clicked()
        {
            let most = stock.lengths.iter().copied().fold(0.0, f64::max);
            stock.lengths.push(2.0 * most.max(1000.0));
        }
    });
    if let Some(k) = gone {
        stock.lengths.remove(k);
    }
    egui::Grid::new("stock").num_columns(2).show(ui, |ui| {
        ui.label(tr("A cut takes"));
        ui.add(len(&mut stock.kerf).speed(0.1).range(0.0..=50.0));
        ui.end_row();
        ui.label(tr("Cut off every bar first"));
        ui.add(len(&mut stock.trim).speed(0.5).range(0.0..=1000.0));
        ui.end_row();
    });
}

/// The bars of one section: each kind drawn with its pieces.
fn section_ui(ui: &mut egui::Ui, p: &Planned) {
    let pal = crate::ui::palette(ui.ctx());
    let [long, left] = p.plan.sums();
    ui.add_space(6.0);
    ui.separator();
    ui.strong(&p.size);
    if !p.plan.bars.is_empty() {
        let share = format!("{:.1}", 100.0 * left / long.max(1e-9));
        ui.label(tf!(
            "{} bars, {} together, {} % of it left",
            p.plan.count(),
            length(long),
            share
        ));
    }
    for b in &p.plan.bars {
        ui.horizontal(|ui| {
            ui.add_sized([30.0, 20.0], egui::Label::new(format!("{} ×", b.count)));
            let size = vec2(ui.available_width().max(120.0), 22.0);
            let (rect, resp) = ui.allocate_exact_size(size, Sense::hover());
            let painter = ui.painter_at(rect);
            painter.rect_filled(rect, 3.0, pal.surface);
            let per = rect.width() as f64 / b.stock;
            let mut at = rect.left() as f64 + per * (b.stock - b.left - b.used(&p.pieces));
            for k in &b.pieces {
                let wide = per * p.pieces[*k].0;
                let one = Rect::from_min_max(
                    pos2(at as f32, rect.top()),
                    pos2((at + wide) as f32, rect.bottom()),
                );
                painter.rect_filled(one.shrink2(vec2(0.5, 1.0)), 2.0, pal.accent_soft);
                let said = crate::cutting::short(p.pieces[*k].0);
                let text = painter.layout_no_wrap(said, FontId::proportional(11.0), pal.text);
                if text.size().x + 4.0 < one.width() {
                    painter.galley(one.center() - 0.5 * text.size(), text, pal.text);
                }
                at += wide + per * b.cut;
            }
            painter.rect_stroke(
                rect,
                3.0,
                Stroke::new(1.0_f32, pal.border),
                StrokeKind::Inside,
            );
            resp.on_hover_text(length(b.stock));
        });
        let all = b.said(&p.pieces);
        ui.label(
            RichText::new(tf!("{}, {} left", all, crate::cutting::short(b.left)))
                .small()
                .weak(),
        );
    }
    if p.plan.best && !p.plan.bars.is_empty() {
        ui.weak(tr("No plan takes less of the stock."));
    }
    for k in &p.plan.over {
        let (l, n) = p.pieces[*k];
        ui.colored_label(
            ui.visuals().warn_fg_color,
            tf!("{} of {} are longer than the bars", n, length(l)),
        );
    }
}
