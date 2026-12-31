//! Sheet metal in the window: the flat pattern of any bent sheet, the rule its bends are
//! developed by, and its DXF.

use super::NurbixApp;
use crate::derived::{Make, Source};
use crate::flat::{laid, own_rule, FlatHow};
use crate::i18n::{tf, tr};
use crate::model::{FaceRef, Geometry};
use eframe::egui;
use nurbix_brep::bend_rule::{BendRule, BendTable, Gives, Row};
use nurbix_brep::unfold::Unfolded;
use nurbix_brep::Xform;
use std::sync::Arc;

/// The flat pattern Properties shows, kept while what it is made of stays.
pub(super) struct Seen {
    from: Vec<Source>,
    how: FlatHow,
    flat: Result<Unfolded, String>,
}

/// What was asked for in the panel of a flat pattern.
#[derive(Default)]
pub(super) struct FlatAsked {
    pub changed: bool,
    pub dxf: bool,
}

fn gives_name(g: Gives) -> &'static str {
    match g {
        Gives::KFactor => "K-factor",
        Gives::Allowance => "Bend allowance",
        Gives::Deduction => "Bend deduction",
    }
}

/// The rows of a bend table, to be changed, read from a file and written to one.
pub(super) fn table_ui(ui: &mut egui::Ui, table: &mut Arc<BendTable>) -> bool {
    let mut now = BendTable::clone(table);
    let mut read = None;
    ui.vertical(|ui| {
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("Gives"));
            egui::ComboBox::from_id_salt("bend-table-gives")
                .selected_text(tr(gives_name(now.gives)))
                .show_ui(ui, |ui| {
                    for g in Gives::ALL {
                        ui.selectable_value(&mut now.gives, g, tr(gives_name(g)));
                    }
                });
        });
        let mut gone = None;
        egui::ScrollArea::vertical()
            .id_salt("bend-table-rows")
            .max_height(180.0)
            .show(ui, |ui| {
                egui::Grid::new("bend-table").striped(true).show(ui, |ui| {
                    for name in ["Thickness", "Radius", "Angle (°)", gives_name(now.gives)] {
                        ui.label(egui::RichText::new(tr(name)).small().weak());
                    }
                    ui.end_row();
                    let gives = now.gives;
                    for (i, r) in now.rows.iter_mut().enumerate() {
                        ui.add(crate::units::len(&mut r.thickness).speed(0.05).range(1e-3..=1e3));
                        ui.add(crate::units::len(&mut r.radius).speed(0.05).range(0.0..=1e4));
                        ui.add(
                            egui::DragValue::new(&mut r.angle)
                                .speed(1.0)
                                .range(0.1..=180.0),
                        );
                        if gives == Gives::KFactor {
                            ui.add(
                                egui::DragValue::new(&mut r.value)
                                    .speed(0.005)
                                    .max_decimals(4),
                            );
                        } else {
                            ui.add(crate::units::len(&mut r.value).speed(0.01));
                        }
                        if ui.small_button("×").clicked() {
                            gone = Some(i);
                        }
                        ui.end_row();
                    }
                });
            });
        if let Some(i) = gone.filter(|_| now.rows.len() > 1) {
            now.rows.remove(i);
        }
        ui.horizontal_wrapped(|ui| {
            if ui.small_button(tr("+ row")).clicked() {
                let last = now.rows.last().copied().unwrap_or(FIRST);
                now.rows.push(last);
            }
            if ui
                .small_button(tr("Read…"))
                .on_hover_text(tr(
                    "A CSV file in millimetres and degrees with the columns thickness, radius, angle and k-factor, allowance or deduction",
                ))
                .clicked()
            {
                read = read_table();
            }
            if ui.small_button(tr("Write…")).clicked() {
                write_table(&now);
            }
        });
        if let Err(e) = now.check() {
            let bad = ui.visuals().error_fg_color;
            ui.colored_label(bad, crate::i18n::tr_said(&e.to_string()));
        }
    });
    if let Some(r) = read {
        match r {
            Ok(t) => now = t,
            Err(e) => {
                rfd::MessageDialog::new()
                    .set_level(rfd::MessageLevel::Warning)
                    .set_title(tr("Bend table"))
                    .set_description(crate::i18n::tr_said(&e))
                    .show();
            }
        }
    }
    let changed = now != **table;
    if changed {
        *table = Arc::new(now);
    }
    changed
}

const FIRST: Row = Row {
    thickness: 1.5,
    radius: 2.0,
    angle: 90.0,
    value: 0.44,
};

fn read_table() -> Option<Result<BendTable, String>> {
    let path = rfd::FileDialog::new()
        .add_filter("CSV", &["csv", "txt"])
        .pick_file()?;
    let name = path.file_stem().map(|n| n.to_string_lossy().into_owned());
    let text = std::fs::read_to_string(&path).map_err(|e| e.to_string());
    Some(
        text.and_then(|t| {
            BendTable::parse(&name.unwrap_or_default(), &t).map_err(|e| e.to_string())
        }),
    )
}

fn write_table(t: &BendTable) {
    let name = if t.name.is_empty() { "bends" } else { &t.name };
    let path = rfd::FileDialog::new()
        .add_filter("CSV", &["csv"])
        .set_file_name(format!("{name}.csv"))
        .save_file();
    let failed = path.and_then(|p| std::fs::write(p, t.to_csv()).err());
    if let Some(e) = failed {
        rfd::MessageDialog::new()
            .set_level(rfd::MessageLevel::Warning)
            .set_title(tr("Bend table"))
            .set_description(tf!("Export failed: {}", e))
            .show();
    }
}

/// A table that says what `k` does of the bends of a sheet, to begin with.
fn table_of(k: f64, thickness: f64, radius: f64) -> Arc<BendTable> {
    Arc::new(BendTable {
        name: String::new(),
        gives: Gives::KFactor,
        rows: vec![Row {
            thickness,
            radius,
            angle: 90.0,
            value: k,
        }],
    })
}

/// The rows of Properties that say what the bends of a sheet metal body take: its K-factor or a
/// table in place of it.
pub(super) fn sheet_rule_ui(ui: &mut egui::Ui, s: &mut nurbix_brep::sheet::SheetMetal) -> bool {
    let mut rule = match &s.table {
        Some(t) => BendRule::Table(t.clone()),
        None => BendRule::K(s.k_factor),
    };
    let changed = rule_rows(ui, &mut rule, s.thickness, s.radius);
    if changed {
        s.table = match rule {
            BendRule::K(k) => {
                s.k_factor = k;
                None
            }
            BendRule::Table(t) => Some(t),
        };
    }
    changed
}

/// The rows of what a bend takes of a sheet `thickness` thick: a K-factor, or a table that
/// begins with what the K-factor gives for the inside radius `radius`.
pub(super) fn rule_rows(
    ui: &mut egui::Ui,
    rule: &mut BendRule,
    thickness: f64,
    radius: f64,
) -> bool {
    let was = matches!(rule, BendRule::Table(_));
    let mut by_table = was;
    ui.label(tr("Bends by"));
    egui::ComboBox::from_id_salt("sheet-rule")
        .selected_text(tr(if by_table { "Bend table" } else { "K-factor" }))
        .show_ui(ui, |ui| {
            ui.selectable_value(&mut by_table, false, tr("K-factor"));
            ui.selectable_value(&mut by_table, true, tr("Bend table"));
        });
    ui.end_row();
    let mut changed = by_table != was;
    if changed {
        *rule = match rule {
            BendRule::K(k) => BendRule::Table(table_of(*k, thickness, radius)),
            BendRule::Table(_) => BendRule::default(),
        };
    }
    match rule {
        BendRule::Table(t) => {
            ui.label(tr("Bend table"));
            changed |= table_ui(ui, t);
        }
        BendRule::K(k) => {
            ui.label(tr("K-factor"));
            changed |= k_ui(ui, k);
        }
    }
    ui.end_row();
    changed
}

fn k_ui(ui: &mut egui::Ui, k: &mut f64) -> bool {
    let drag = egui::DragValue::new(k).speed(0.005).range(0.0..=1.0);
    ui.add(drag.max_decimals(3)).changed()
}

/// Properties of a flat pattern: the rule of its bends, its size, and the bends one by one.
pub(super) fn flat_ui(
    ui: &mut egui::Ui,
    from: &[Source],
    how: &mut FlatHow,
    seen: &mut Option<Seen>,
) -> FlatAsked {
    let mut asked = FlatAsked::default();
    let Some(source) = from.first() else {
        return asked;
    };
    if !(seen.as_ref()).is_some_and(|s| s.from == from && s.how == *how) {
        *seen = Some(Seen {
            from: from.to_vec(),
            how: how.clone(),
            flat: laid(how, source),
        });
    }
    let flat = seen.as_ref().map(|s| &s.flat);
    // what the bends take: as the sheet has it, or a rule of its own
    let own = own_rule(&source.of.geom);
    let kind = |r: &Option<BendRule>| match r {
        None if own.is_some() => 0,
        None | Some(BendRule::K(_)) => 1,
        Some(BendRule::Table(_)) => 2,
    };
    const NAMES: [&str; 3] = ["as the sheet has it", "K-factor", "Bend table"];
    let was = kind(&how.rule);
    let mut now = was;
    egui::Grid::new("flat-rule").num_columns(2).show(ui, |ui| {
        ui.label(tr("Bends by"));
        egui::ComboBox::from_id_salt("flat-rule-kind")
            .selected_text(tr(NAMES[now]))
            .show_ui(ui, |ui| {
                for (i, name) in NAMES.iter().enumerate().skip(own.is_none() as usize) {
                    ui.selectable_value(&mut now, i, tr(name));
                }
            });
        ui.end_row();
        let k = match (&how.rule, &own) {
            (Some(BendRule::K(k)), _) | (None, Some(BendRule::K(k))) => *k,
            _ => 0.44,
        };
        if now != was {
            let first = flat.and_then(|f| f.as_ref().ok());
            let radius = first
                .and_then(|f| f.bends.first())
                .map_or(2.0, |b| b.radius);
            let thickness = first.map_or(1.5, |f| f.thickness);
            how.rule = match now {
                0 => None,
                1 => Some(BendRule::K(k)),
                _ => Some(BendRule::Table(table_of(k, thickness, radius))),
            };
            asked.changed = true;
        }
        match &mut how.rule {
            Some(BendRule::Table(t)) => {
                ui.label(tr("Bend table"));
                asked.changed |= table_ui(ui, t);
                ui.end_row();
            }
            rule if now == 1 => {
                let mut k = k;
                ui.label(tr("K-factor"));
                if k_ui(ui, &mut k) {
                    *rule = Some(BendRule::K(k));
                    asked.changed = true;
                }
                ui.end_row();
            }
            _ => {}
        }
        ui.label(tr("Strokes of a wide bend"));
        let mut n = how.strokes.max(1);
        let hint = tr("Bends with an inside radius of more than five times the thickness are made in so many strokes of the press brake: as many lines, each with its part of the angle");
        let v = egui::DragValue::new(&mut n).range(1..=60);
        if ui.add(v).on_hover_text(hint).changed() {
            how.strokes = n;
            asked.changed = true;
        }
        ui.end_row();
        if let Some(Ok(f)) = flat {
            let (lo, hi) = f.bounds();
            ui.label(tr("Thickness"));
            ui.label(crate::units::length(f.thickness));
            ui.end_row();
            ui.label(tr("Size laid flat"));
            ui.label(format!(
                "{} × {}",
                crate::units::length(hi[0] - lo[0]),
                crate::units::length(hi[1] - lo[1])
            ));
            ui.end_row();
        }
    });
    match flat {
        Some(Ok(f)) => {
            if f.left_out > 0.01 {
                ui.weak(tf!(
                    "{:.0}% of the body stands on the sheet or in it and is left out",
                    100.0 * f.left_out
                ));
            }
            if !f.bends.is_empty() {
                ui.add_space(4.0);
                bends_ui(ui, f);
            }
            asked.dxf = ui.button(tr("Flat pattern (DXF)…")).clicked();
        }
        Some(Err(e)) => {
            let bad = ui.visuals().error_fg_color;
            ui.colored_label(bad, crate::i18n::tr_said(e));
        }
        None => {}
    }
    asked
}

/// The bends, one a row: the angle and the way it goes, the inside radius, how long it is and
/// what it takes.
fn bends_ui(ui: &mut egui::Ui, f: &Unfolded) {
    egui::Grid::new("flat-bends").striped(true).show(ui, |ui| {
        for name in ["Angle", "Radius", "Length", "Bend allowance"] {
            ui.label(egui::RichText::new(tr(name)).small().weak());
        }
        ui.end_row();
        for b in &f.bends {
            let up = b.angle > 0.0;
            let sign = if up { "↑" } else { "↓" };
            ui.label(format!("{sign} {:.1}°", b.angle.abs()))
                .on_hover_text(tr(if up {
                    "bent up, towards the side looked at"
                } else {
                    "bent down, away from the side looked at"
                }));
            ui.label(crate::units::length(b.radius));
            let long: f64 = b.lines.iter().map(|l| (l[1] - l[0]).length()).sum();
            ui.label(crate::units::length(long));
            ui.label(crate::units::length(b.allowance));
            ui.end_row();
        }
    });
}

impl NurbixApp {
    /// Lays the selected body flat, seen from the face picked on it if there is one.
    pub(super) fn flat_of_selected(&mut self) {
        let Some(id) = self.selected else { return };
        self.when_built(move |app| {
            let face = app.selected_face.filter(|(b, _)| *b == id).map(|(_, f)| f);
            app.flat_pattern(id, face);
        });
    }

    /// The flat pattern of body `id`, seen from its face `face`, as a new body beside it.
    pub(super) fn flat_pattern(&mut self, id: u64, face: Option<usize>) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let source = Source::new(b, Xform::IDENTITY);
        let face = face.and_then(|f| FaceRef::of(&source.part().ok()?, f));
        let name = b.name.clone();
        self.add_linked(
            vec![source],
            Make::Flat(FlatHow {
                face,
                ..FlatHow::default()
            }),
            |e| tf!("Flat pattern: {}", crate::i18n::tr_said(&e)),
            move |app, id, _| {
                app.rename(id, tf!("{} flat", name));
                app.status = tf!("Flat pattern of {} added", name);
            },
        );
    }

    /// Writes the flat pattern of body `id` as a DXF: a flat pattern as it is, another body laid
    /// flat for it.
    pub(super) fn export_flat(&mut self, id: u64) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let made = match &b.geom {
            Geometry::Linked {
                from,
                make: Make::Flat(how),
            } => from.first().map(|s| laid(how, s)),
            _ => Some(laid(&FlatHow::default(), &Source::new(b, Xform::IDENTITY))),
        };
        let flat = match made {
            Some(Ok(f)) => f,
            Some(Err(e)) => {
                self.status = tf!("Flat pattern: {}", crate::i18n::tr_said(&e));
                return;
            }
            None => return,
        };
        let Some(path) = rfd::FileDialog::new()
            .add_filter("DXF", &["dxf"])
            .set_file_name("flat.dxf")
            .save_file()
        else {
            return;
        };
        self.status = match std::fs::write(&path, flat.to_dxf()) {
            Ok(()) => tf!("Flat pattern written to {}", path.display()),
            Err(e) => tf!("Export failed: {}", e),
        };
    }
}
