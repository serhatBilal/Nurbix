//! The tables of a drawing's sheet: the holes of a view and the revisions, set in the Drawing
//! window.

use super::drawing::Preview;
use crate::i18n::tr;
use eframe::egui;
use nurbix_mesh::drawing::{Drawn, Revision, Setup, Side};

/// The mark after `last`: 1, 2 … after a number, else A, B … Z, AA (I, O and Q are left out).
fn next_mark(last: Option<&str>) -> String {
    let Some(last) = last.map(str::trim).filter(|l| !l.is_empty()) else {
        return "A".into();
    };
    if let Ok(n) = last.parse::<u32>() {
        return n.saturating_add(1).to_string();
    }
    let letters: Vec<char> = "ABCDEFGHJKLMNPRSTUVWXYZ".chars().collect();
    let mut out: Vec<char> = last.to_uppercase().chars().collect();
    for k in (0..out.len()).rev() {
        match letters.iter().position(|l| *l == out[k]) {
            Some(i) if i + 1 < letters.len() => {
                out[k] = letters[i + 1];
                return out.into_iter().collect();
            }
            Some(_) => out[k] = 'A',
            // (a mark of another kind is the user's to go on from)
            None => return String::new(),
        }
    }
    out.insert(0, 'A');
    out.into_iter().collect()
}

/// The tables of the sheet `setup`.
pub(super) fn tables_ui(ui: &mut egui::Ui, setup: &mut Setup, p: &Preview) {
    if !crate::ui::section(ui, tr("Tables")) {
        return;
    }
    // the holes of a view, for the sheet of a single part
    let part = p.views.as_ref().is_none_or(|(_, ann)| ann.gdt);
    let sides: Vec<Side> = (setup.views.iter())
        .filter_map(|v| match v.drawn {
            Drawn::Side(s) if s.flat() => Some(s),
            _ => None,
        })
        .collect();
    ui.add_enabled_ui(part && !sides.is_empty(), |ui| {
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("Holes")).on_hover_text(tr(
                "The round holes of a view in a table: their places from its corner, sizes and depths. On the view each has its tag instead of a callout.",
            ));
            let said = match setup.hole_table.as_deref() {
                None => tr("none"),
                Some("") => tr("of the view with the most"),
                Some(v) => tr(Side::of_name(v).unwrap_or_default().name()),
            };
            egui::ComboBox::from_id_salt("hole-table")
                .selected_text(said)
                .show_ui(ui, |ui| {
                    let of = &mut setup.hole_table;
                    ui.selectable_value(of, None, tr("none"));
                    let most = Some(String::new());
                    ui.selectable_value(of, most, tr("of the view with the most"));
                    for s in &sides {
                        ui.selectable_value(of, Some(s.name().into()), tr(s.name()));
                    }
                });
        });
    })
    .response
    .on_disabled_hover_text(tr("for the sheet of a single part"));
    if p.views
        .as_ref()
        .is_some_and(|(_, ann)| !ann.bends.is_empty())
    {
        ui.checkbox(&mut setup.bend_table, tr("Bends"))
            .on_hover_text(tr(
                "The bends of the flat pattern in a table: which way, angle, inside radius, length and what they take of the flat sheet. On the view each has its tag instead of a note.",
            ));
    }
    if p.views
        .as_ref()
        .is_some_and(|(_, ann)| !ann.cuts.is_empty())
    {
        ui.checkbox(&mut setup.cut_table, tr("Cut list"))
            .on_hover_text(tr(
                "What the members of a frame are cut from in a table, or the parts of a pipe run: count, section, length, cuts and mass. Each piece has a balloon in the isometric view of a frame or run drawn alone.",
            ));
    }
    // the revisions: a card of two lines each
    ui.label(tr("Revisions"));
    let mut gone = None;
    for (k, r) in setup.revisions.iter_mut().enumerate() {
        ui.horizontal(|ui| {
            let mut field = |to: &mut String, wide: f32, hint: &str| {
                let edit = egui::TextEdit::singleline(to).hint_text(tr(hint));
                ui.add_sized([wide, 24.0], edit);
            };
            field(&mut r.mark, 34.0, "A");
            field(&mut r.what, 172.0, "what was changed");
            if ui
                .small_button("×")
                .on_hover_text(tr("take the revision off"))
                .clicked()
            {
                gone = Some(k);
            }
        });
        ui.horizontal(|ui| {
            ui.add_space(42.0);
            let mut field = |to: &mut String, wide: f32, hint: &str| {
                let edit = egui::TextEdit::singleline(to).hint_text(tr(hint));
                ui.add_sized([wide, 24.0], edit);
            };
            field(&mut r.date, 96.0, "Date");
            field(&mut r.by, 68.0, "by whom");
        });
        ui.add_space(4.0);
    }
    if let Some(k) = gone {
        setup.revisions.remove(k);
    }
    if ui
        .button(tr("+ Revision"))
        .on_hover_text(tr(
            "A row in the table at the sheet's upper right corner. The last one is written in the title block, when no revision is typed there.",
        ))
        .clicked()
    {
        let last = setup.revisions.last();
        setup.revisions.push(Revision {
            mark: next_mark(last.map(|r| r.mark.as_str())),
            date: crate::revisions::today(),
            by: last.map_or_else(|| setup.title.drawn_by.clone(), |r| r.by.clone()),
            ..Revision::default()
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_next_revision_goes_on_from_the_last() {
        for (last, next) in [
            (None, "A"),
            (Some(" "), "A"),
            (Some("A"), "B"),
            (Some("h"), "J"),
            (Some("Z"), "AA"),
            (Some("AZ"), "BA"),
            (Some("09"), "10"),
            (Some("3"), "4"),
            (Some("R1"), ""),
        ] {
            assert_eq!(next_mark(last), next, "{last:?}");
        }
    }
}
