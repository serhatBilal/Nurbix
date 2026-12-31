//! What is written about parts: the Part data section of the inspector and the Bill of materials
//! window, where numbers, descriptions and the user's own fields are filled in as in a table.

use super::*;
use crate::assembly::write_field;
use crate::card::{fields, next_number, Card, DESCRIPTION, NUMBER};
use crate::i18n::tr;

/// The lines of the list with how deep each lies, and the user's own fields it has columns for.
type Listed = (Vec<(usize, BomLine)>, Vec<String>);

#[derive(Default)]
pub(super) struct Cards {
    /// The list as it was when a field in it was entered: its lines stay where they are while
    /// something is typed.
    held: Option<Listed>,
    /// The field typed in: all that is typed while in it is one undo step.
    typing: Option<egui::Id>,
    /// Fields added here that nothing is written in yet.
    added: Vec<String>,
    /// The name of the next field to add.
    name: String,
    /// What the numbers given look like.
    pattern: String,
}

/// What a field is called: the user's own as they were given.
fn field_name(name: &str) -> &str {
    match name {
        NUMBER => tr("Part number"),
        DESCRIPTION => tr("Description"),
        own => own,
    }
}

impl NurbixApp {
    /// The user's own fields: those written on any part, then those added.
    fn own_fields(&self) -> Vec<String> {
        let defs = self.bodies.assembly.defs.iter().map(|d| &d.card);
        let all = self.bodies.iter().map(|b| &b.card).chain(defs);
        let mut out = fields(all);
        out.retain(|f| f != NUMBER && f != DESCRIPTION);
        for f in &self.cards.added {
            if !out.contains(f) {
                out.push(f.clone());
            }
        }
        out
    }

    /// A field to fill in; `write` puts in what was typed. Whether the cursor is in it.
    fn card_field(
        &mut self,
        ui: &mut egui::Ui,
        id: egui::Id,
        value: &str,
        width: f32,
        write: impl FnOnce(&mut Self, &str),
    ) -> bool {
        let mut text = value.to_string();
        // (in a table a field of a wished width gets narrower with its column)
        let size = egui::vec2(width, ui.spacing().interact_size.y);
        let r = ui.add_sized(size, egui::TextEdit::singleline(&mut text).id(id));
        if r.changed() {
            write(self, &text);
            if self.cards.typing != Some(id) {
                self.edit_started = true;
            }
            self.cards.typing = Some(id);
            self.dirty = true;
            self.edits += 1;
        }
        if !r.has_focus() && self.cards.typing == Some(id) {
            self.cards.typing = None;
        }
        r.has_focus()
    }

    /// The fields of a part one under another: of the definition `def`, else of `body`.
    fn card_rows(&mut self, ui: &mut egui::Ui, def: Option<u64>, body: u64, card: &Card) {
        let own = self.own_fields();
        let key = ui.scope_id().with(("part data", def, body));
        egui::Grid::new(key).num_columns(2).show(ui, |ui| {
            let fixed = [NUMBER, DESCRIPTION].map(String::from);
            for name in fixed.iter().chain(&own) {
                // (the user's own names are as they were given)
                ui.label(field_name(name));
                self.card_field(ui, key.with(name), card.get(name), 170.0, |app, text| {
                    let bodies = if def.is_some() { vec![] } else { vec![body] };
                    write_field(&mut app.bodies, def, &bodies, name, text);
                });
                ui.end_row();
            }
        });
        self.add_field(ui);
    }

    /// A name and a button: a field of the user's own on every part.
    fn add_field(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            let hint = tr("Supplier, finish…");
            ui.add(
                egui::TextEdit::singleline(&mut self.cards.name)
                    .hint_text(hint)
                    .desired_width(120.0),
            );
            let name = self.cards.name.trim().to_string();
            let fixed = [NUMBER, DESCRIPTION];
            let known = fixed.iter().any(|f| *f == name || tr(f) == name);
            let ok = !name.is_empty() && !known && !self.own_fields().contains(&name);
            let r = ui.add_enabled(ok, egui::Button::new(tr("Add a field")));
            if r.on_hover_text(tr("a field of your own for every part, also in the lists"))
                .clicked()
            {
                self.cards.added.push(name);
                self.cards.name.clear();
            }
        });
    }

    /// In the inspector: the number, the description and the user's own fields of the body.
    pub(super) fn part_data_section(&mut self, ui: &mut egui::Ui, id: u64) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let card = b.card.clone();
        let filed = b
            .member
            .is_some_and(|p| self.bodies.assembly.body_in_file(p.def));
        if !crate::ui::section(ui, tr("Part data")) {
            return;
        }
        if filed {
            for name in fields([&card]) {
                ui.label(format!("{}: {}", field_name(&name), card.get(&name)));
            }
            ui.weak(tr("It is written in the part's own file."));
            return;
        }
        self.card_rows(ui, None, id, &card);
    }

    /// The same of the component a body is in, where it is more than that body.
    pub(super) fn component_card(&mut self, ui: &mut egui::Ui, id: u64, def: u64) {
        let a = &self.bodies.assembly;
        if a.only_body(def).is_some() || a.card_in_file(def) {
            return;
        }
        let card = a.card(def);
        self.card_rows(ui, Some(def), id, &card);
    }

    /// The bill of materials as it is now.
    fn listed(&self) -> Listed {
        let parts = self.bodies.assembly.comps.is_empty() || !self.bom_tree;
        let lines = if parts {
            let lines = bom_lines(&self.bodies, |b| self.body_mass(b));
            lines.into_iter().map(|l| (0, l)).collect()
        } else {
            crate::model::bom_tree(&self.bodies, |b| self.body_mass(b))
        };
        (lines, self.own_fields())
    }

    pub(super) fn bom_ui(&mut self, ctx: &egui::Context) {
        if !self.bom_open {
            self.cards.held = None;
            return;
        }
        let (lines, own) = self.cards.held.take().unwrap_or_else(|| self.listed());
        let mut open = true;
        let mut save = false;
        let mut inside = false;
        let mut typed: Vec<(usize, String, String)> = Vec::new();
        crate::ui::task_window(tr("Bill of materials"))
            .open(&mut open)
            .floating(900.0, 400.0)
            .show(ctx, |ui| {
                if !self.bodies.assembly.comps.is_empty() {
                    ui.horizontal(|ui| {
                        ui.selectable_value(&mut self.bom_tree, false, tr("Parts"))
                            .on_hover_text(tr("every body counted, wherever it is"));
                        ui.selectable_value(&mut self.bom_tree, true, tr("By component"))
                            .on_hover_text(tr("each component with what one of it holds"));
                    });
                    ui.add_space(4.0);
                }
                egui::ScrollArea::horizontal().show(ui, |ui| {
                    egui::Grid::new("bom").striped(true).show(ui, |ui| {
                        for h in ["#", NUMBER, "Name", DESCRIPTION, "Qty", "Material"] {
                            ui.strong(tr(h));
                        }
                        for h in ["Unit mass", "Total"] {
                            ui.strong(tr(h));
                        }
                        for f in &own {
                            ui.strong(f);
                        }
                        ui.end_row();
                        for (i, (depth, l)) in lines.iter().enumerate() {
                            let filed = crate::assembly::line_in_file(&self.bodies, l);
                            let mut field = |ui: &mut egui::Ui, name: &str, width: f32| {
                                if filed {
                                    ui.label(l.card.get(name))
                                        .on_hover_text(tr("It is written in the part's own file."));
                                    return;
                                }
                                let key = (l.def, l.bodies.first(), name);
                                let id = egui::Id::unique("bom field").with(key);
                                let value = l.card.get(name);
                                inside |= self.card_field(ui, id, value, width, |app, text| {
                                    write_field(&mut app.bodies, l.def, &l.bodies, name, text);
                                    typed.push((i, name.into(), text.into()));
                                });
                            };
                            let num = |m: Option<f64>| m.map_or("-".into(), |m| format!("{m:.4}"));
                            ui.label((i + 1).to_string());
                            field(ui, NUMBER, 90.0);
                            ui.horizontal(|ui| {
                                ui.add_space(*depth as f32 * 16.0);
                                ui.label(&l.name);
                            });
                            field(ui, DESCRIPTION, 170.0);
                            ui.label(l.qty.to_string());
                            ui.label(if l.density.is_nan() {
                                "-"
                            } else {
                                tr(material_name(l.density))
                            });
                            ui.label(num(l.unit_mass));
                            ui.label(num(l.total_mass()));
                            for f in &own {
                                field(ui, f, 100.0);
                            }
                            ui.end_row();
                        }
                    });
                });
                let top = lines.iter().filter(|(depth, _)| *depth == 0);
                let top: Vec<&BomLine> = top.map(|(_, l)| l).collect();
                let total: f64 = top.iter().filter_map(|l| l.total_mass()).sum::<f64>() + 0.0;
                ui.separator();
                ui.label(tf!(
                    "{} parts, total mass {:.4}",
                    top.iter().map(|l| l.qty).sum::<usize>(),
                    total
                ));
                ui.horizontal_wrapped(|ui| {
                    let blank = lines.iter().any(|(_, l)| {
                        l.card.number.trim().is_empty()
                            && !crate::assembly::line_in_file(&self.bodies, l)
                    });
                    let pattern = &mut self.cards.pattern;
                    if pattern.is_empty() {
                        *pattern = "P-001".into();
                    }
                    ui.add(egui::TextEdit::singleline(pattern).desired_width(80.0))
                        .on_hover_text(tr("the first number; the others count on from it"));
                    let like = pattern.clone();
                    let ok = blank && next_number(&like, &[]).is_some();
                    let r = ui.add_enabled(ok, egui::Button::new(tr("Number those without one")));
                    if r.clicked()
                        && crate::assembly::number_lines(&mut self.bodies, &lines, &like) > 0
                    {
                        self.edit_started = true;
                    }
                    ui.separator();
                    self.add_field(ui);
                    ui.separator();
                    save = ui.button(tr("Export CSV…")).clicked();
                });
            });
        if inside {
            let mut lines = lines;
            for (i, name, text) in typed {
                lines[i].1.card.set(&name, &text);
            }
            self.cards.held = Some((lines, own));
        }
        if save {
            self.export_bom();
        }
        self.bom_open = open;
    }

    fn export_bom(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("CSV", &["csv"])
            .set_file_name("bom.csv")
            .save_file()
        else {
            return;
        };
        let material = |d| material_name(d).to_string();
        let (lines, _) = self.listed();
        let csv = if self.bodies.assembly.comps.is_empty() || !self.bom_tree {
            let flat: Vec<BomLine> = lines.into_iter().map(|(_, l)| l).collect();
            bom_csv(&flat, material)
        } else {
            crate::model::bom_tree_csv(&lines, material)
        };
        self.status = match std::fs::write(&path, csv) {
            Ok(()) => tf!("BOM written to {}", path.display()),
            Err(e) => tf!("BOM export failed: {}", e),
        };
    }
}
