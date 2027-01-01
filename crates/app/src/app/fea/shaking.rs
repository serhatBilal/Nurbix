//! The panel of a study of vibration, and the curve that comes of it.

use super::*;
use crate::strength::shaken::Pulse;

/// What shakes the body, and how.
pub(super) fn shaken_ui(ui: &mut egui::Ui, study: &mut Study) {
    if !study.kind.shaken() || !crate::ui::section(ui, tr("What shakes it")) {
        return;
    }
    let kind = study.kind;
    let s = &mut study.shaking;
    crate::ui::rows(ui, "study_shaken", |ui| {
        crate::ui::named(ui, tr("Shaken by"));
        let mut base = s.base.is_some();
        choice(ui, "study_base", &mut base, &[false, true], &|b| match b {
            true => "its supports, shaken",
            false => "the loads on it",
        });
        if base != s.base.is_some() {
            s.base = base.then_some([0.0, 0.0, 1.0]);
        }
        ui.end_row();
        if let Some(b) = &mut s.base {
            crate::ui::named(
                ui,
                tr(match kind {
                    Kind::Random => "Along X, Y, Z",
                    _ => "Shake X, Y, Z (g)",
                }),
            );
            ui.horizontal(|ui| {
                for v in b {
                    number(ui, v, 0.1, [-1e6, 1e6]);
                }
            });
            ui.end_row();
        }
        crate::ui::named(ui, tr("Damping (%)")).on_hover_text(tr("Of the critical one, the same in every mode: below 1 for a bare part, 2 to 4 for a welded frame, 3 to 7 with bolted joints"));
        number(ui, &mut s.damping, 0.05, [0.01, 99.0]);
        ui.end_row();
        match kind {
            Kind::Harmonic => {
                crate::ui::named(ui, tr("From, to (Hz)"))
                    .on_hover_text(tr("To 0: as far as the modes asked for go"));
                ui.horizontal(|ui| {
                    for v in &mut s.range {
                        number(ui, v, 1.0, [0.0, 1e9]);
                    }
                });
                ui.end_row();
            }
            Kind::Transient => {
                crate::ui::named(ui, tr("In time"));
                crate::ui::list(ui, "study_pulse", 168.0)
                    .selected_text(tr(s.pulse.label()))
                    .show_ui(ui, |ui| {
                        for p in Pulse::all() {
                            let on = p.label() == s.pulse.label();
                            if ui.selectable_label(on, tr(p.label())).clicked() && !on {
                                s.pulse = p;
                            }
                        }
                    });
                ui.end_row();
                if !matches!(s.pulse, Pulse::Sudden | Pulse::Table(_)) {
                    crate::ui::named(ui, tr("Lasts (ms)"));
                    number(ui, &mut s.lasts, 0.1, [1e-3, 1e7]);
                    ui.end_row();
                }
                crate::ui::named(ui, tr("Looked at for (ms)"))
                    .on_hover_text(tr("0: some swings beyond the end of it"));
                number(ui, &mut s.until, 1.0, [0.0, 1e7]);
                ui.end_row();
            }
            _ => {}
        }
    });
    match (kind, &mut s.pulse) {
        (Kind::Transient, Pulse::Table(t)) => table_ui(ui, t, ["ms", "share"]),
        (Kind::Random, _) => {
            let level = if s.base.is_some() {
                "g²/Hz"
            } else {
                "share²/Hz"
            };
            table_ui(ui, &mut s.levels, ["Hz", level]);
        }
        _ => {}
    }
}

/// Pairs of numbers, one below the other.
fn table_ui(ui: &mut egui::Ui, rows: &mut Vec<[f64; 2]>, heads: [&str; 2]) {
    let mut gone = None;
    egui::Grid::new("study_table").striped(true).show(ui, |ui| {
        heads.iter().for_each(|h| drop(ui.weak(tr(h))));
        ui.end_row();
        let many = rows.len() > 1;
        for (k, r) in rows.iter_mut().enumerate() {
            number(ui, &mut r[0], 1.0, [0.0, 1e9]);
            let by = 0.02 * r[1].abs().max(1e-4);
            number(ui, &mut r[1], by, [-1e9, 1e9]);
            if many && ui.small_button("×").clicked() {
                gone = Some(k);
            }
            ui.end_row();
        }
    });
    if let Some(k) = gone {
        rows.remove(k);
    }
    if ui.small_button("+").clicked() {
        let last = rows.last().copied().unwrap_or([0.0, 1.0]);
        rows.push([last[0] + 1.0f64.max(0.5 * last[0]), last[1]]);
    }
}

/// The largest movement or stress over frequencies or times.
pub(super) fn curve_ui(ui: &mut egui::Ui, o: &Outcome, m: Measure) {
    let pal = crate::ui::palette(ui.ctx());
    let (k, unit) = match m {
        Measure::Moved => (1, "mm"),
        _ => (2, "MPa"),
    };
    let swings = o.kind == Kind::Harmonic;
    let across = if swings { "Hz" } else { "ms" };
    let (Some(first), Some(last)) = (o.curve.first(), o.curve.last()) else {
        return;
    };
    let most = o.curve.iter().map(|c| c[k]).fold(1e-300, f64::max);
    let least = o
        .curve
        .iter()
        .map(|c| c[k])
        .filter(|v| *v > 0.0)
        .fold(most, f64::min);
    // swings go through decades: their heights are told apart by these
    let top = most.log10().ceil();
    let low = least.log10().floor().clamp(top - 6.0, top - 1.0);
    let up = |v: f64| match swings {
        true => (v.max(1e-300).log10() - low) / (top - low),
        false => v / most,
    };
    let size = egui::vec2(ui.available_width().min(320.0), 130.0);
    let (rect, resp) = ui.allocate_exact_size(size, egui::Sense::hover());
    let plot = Rect::from_min_max(
        rect.min + egui::vec2(46.0, 18.0),
        rect.max - egui::vec2(8.0, 18.0),
    );
    let painter = ui.painter_at(rect);
    let wide = (last[0] - first[0]).max(1e-300);
    let at = |x: f64, v: f64| {
        Pos2::new(
            plot.left() + ((x - first[0]) / wide) as f32 * plot.width(),
            plot.bottom() - up(v).clamp(0.0, 1.0) as f32 * plot.height(),
        )
    };
    let font = egui::FontId::proportional(10.5);
    let ticks: Vec<f64> = match swings {
        true => (low as i32..=top as i32).map(|d| 10f64.powi(d)).collect(),
        false => vec![0.0, 0.5 * most, most],
    };
    let every = ticks.len().div_ceil(5);
    for (i, v) in ticks.iter().enumerate() {
        let y = at(first[0], *v).y;
        painter.line_segment(
            [Pos2::new(plot.left(), y), Pos2::new(plot.right(), y)],
            Stroke::new(1.0, pal.border),
        );
        if i % every == 0 {
            painter.text(
                Pos2::new(plot.left() - 5.0, y),
                egui::Align2::RIGHT_CENTER,
                short(*v),
                font.clone(),
                pal.text_dim,
            );
        }
    }
    let head = format!(
        "{} ({unit})",
        tr(if k == 1 {
            "Displacement"
        } else {
            "Von Mises stress"
        })
    );
    painter.text(
        rect.left_top(),
        egui::Align2::LEFT_TOP,
        head,
        font.clone(),
        pal.text_dim,
    );
    for (x, side) in [
        (first[0], egui::Align2::LEFT_BOTTOM),
        (last[0], egui::Align2::RIGHT_BOTTOM),
    ] {
        let p = Pos2::new(at(x, most).x, rect.bottom());
        painter.text(
            p,
            side,
            format!("{} {across}", short(x)),
            font.clone(),
            pal.text_dim,
        );
    }
    // (of many points within one dot of the screen the highest and the lowest are enough)
    let by = o.curve.len().div_ceil(300);
    let line: Vec<Pos2> = (o.curve.chunks(by))
        .flat_map(|c| {
            let of = |up: bool| {
                let all = c.iter().copied();
                all.reduce(|a, b| if (b[k] > a[k]) == up { b } else { a })
                    .unwrap_or(c[0])
            };
            let (mut a, mut b) = (of(true), of(false));
            if a[0] > b[0] {
                std::mem::swap(&mut a, &mut b);
            }
            [at(a[0], a[k]), at(b[0], b[k])]
        })
        .collect();
    painter.add(egui::Shape::line(line, Stroke::new(2.0, pal.accent)));
    if let Some(p) = resp.hover_pos() {
        let near = (o.curve.iter()).min_by(|a, b| {
            (at(a[0], most).x - p.x)
                .abs()
                .total_cmp(&(at(b[0], most).x - p.x).abs())
        });
        if let Some(c) = near {
            painter.circle_filled(at(c[0], c[k]), 4.0, pal.accent);
            resp.on_hover_text_at_pointer(format!(
                "{} {across}: {} {unit}",
                short(c[0]),
                short(c[k])
            ));
        }
    }
}
