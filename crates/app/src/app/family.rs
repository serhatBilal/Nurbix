//! The Part family window (Edit ▸ Part family…): the project's configurations as one table, a
//! member to a row and what they differ in to a column; to and from spreadsheets, and every
//! member written to files at once.

use super::*;
use crate::family::{self, Column};

/// The window and what goes on behind it.
#[derive(Default)]
pub(super) struct FamilyTool {
    pub open: bool,
    /// The clipboard was asked for: the next paste is for the table.
    pub pasting: bool,
    job: Option<Writing>,
    /// What came of the members written last.
    told: Vec<Result<String, String>>,
    /// Why the text taken last is no table.
    refused: Option<String>,
}

/// Members being written to files.
struct Writing {
    said: std::sync::mpsc::Receiver<Said>,
    at: usize,
    count: usize,
}

enum Said {
    At(usize),
    Done(Vec<Result<String, String>>),
}

const NAME_WIDTH: f32 = 150.0;
const CELL_WIDTH: f32 = 96.0;
const ROW_HEIGHT: f32 = 24.0;

/// The formats every member can be written in: (extension, name).
const FORMATS: [(&str, &str); 11] = [
    ("step", "STEP"),
    ("iges", "IGES"),
    ("sat", "SAT"),
    ("stl", "STL"),
    ("3mf", "3MF"),
    ("obj", "OBJ"),
    ("glb", "glTF"),
    ("nbx", "Nurbix project"),
    ("pdf", "Drawing (PDF)"),
    ("dxf", "Drawing (DXF)"),
    ("dwg", "Drawing (DWG)"),
];

/// What the window asks for.
#[derive(Default)]
struct Asked {
    activate: Option<Option<usize>>,
    /// The cells changed: the values are put in the model again.
    changed: bool,
    /// Which features are left out changed.
    features: bool,
    gone: Option<usize>,
    copy_of: Option<usize>,
    new: bool,
    add: Option<Column>,
    drop: Option<Column>,
    open_file: bool,
    save_file: bool,
    paste: bool,
    write: Option<&'static str>,
}

/// A cell of the table's fixed size.
fn fixed(ui: &mut egui::Ui, width: f32, add: impl FnOnce(&mut egui::Ui)) {
    ui.allocate_ui_with_layout(
        egui::vec2(width, ROW_HEIGHT),
        egui::Layout::left_to_right(egui::Align::Center),
        |ui| {
            ui.set_min_size(egui::vec2(width, ROW_HEIGHT));
            ui.set_max_width(width);
            add(ui);
        },
    );
}

impl NurbixApp {
    pub(super) fn family_ui(&mut self, ctx: &egui::Context) {
        self.family_written(ctx);
        if !self.family.open {
            return;
        }
        if self.family.pasting {
            let pasted = ctx.input_mut(|i| {
                let at = i
                    .events
                    .iter()
                    .position(|e| matches!(e, egui::Event::Paste(_)))?;
                match i.events.remove(at) {
                    egui::Event::Paste(t) => Some(t),
                    _ => None,
                }
            });
            if let Some(text) = pasted {
                self.family.pasting = false;
                self.take_family(&text);
            }
        }
        let mut asked = Asked::default();
        let mut open = true;
        crate::ui::task_window(tr("Part family"))
            .open(&mut open)
            .floating(860.0, 460.0)
            .show(ctx, |ui| self.family_table(ui, &mut asked));
        self.family.open = open;
        self.family_asked(ctx, asked);
    }

    fn family_table(&mut self, ui: &mut egui::Ui, asked: &mut Asked) {
        let cols = family::columns(&self.settings);
        ui.horizontal_wrapped(|ui| {
            if ui
                .button(tr("+ Member"))
                .on_hover_text(tr("another part of the family: a row of the table"))
                .clicked()
            {
                asked.new = true;
            }
            ui.add_enabled_ui(!self.settings.configurations.is_empty(), |ui| {
                ui.menu_button(tr("+ Column"), |ui| {
                    self.family_columns_menu(ui, &cols, asked)
                });
            });
            ui.separator();
            if ui
                .button(tr("Open CSV…"))
                .on_hover_text(tr(
                    "The first row says what the columns are: names of parameters (new ones are \
                     made), after the members' names. The members there are now are replaced.",
                ))
                .clicked()
            {
                asked.open_file = true;
            }
            let any = !self.settings.configurations.is_empty();
            if ui
                .add_enabled(any, egui::Button::new(tr("Save CSV…")))
                .clicked()
            {
                asked.save_file = true;
            }
            if ui
                .add_enabled(any, egui::Button::new(tr("Copy")))
                .on_hover_text(tr("the table, for a spreadsheet"))
                .clicked()
            {
                let text =
                    family::to_text(&self.settings, &self.bodies, '\t', crate::i18n::turkish());
                ui.ctx().copy_text(text);
                self.status = tr("The table is copied: paste it into a spreadsheet").into();
            }
            if ui
                .button(tr("Paste"))
                .on_hover_text(tr(
                    "a table copied from a spreadsheet, in place of this one",
                ))
                .clicked()
            {
                asked.paste = true;
            }
            ui.separator();
            ui.add_enabled_ui(any && self.family.job.is_none(), |ui| {
                ui.menu_button(tr("Write all members"), |ui| {
                    for (ext, name) in FORMATS {
                        if ui.button(tr(name)).clicked() {
                            asked.write = Some(ext);
                            ui.close();
                        }
                    }
                })
                .response
                .on_hover_text(tr("each member in a file of its own"));
            });
        });
        if let Some(j) = &self.family.job {
            ui.add(
                egui::ProgressBar::new(j.at as f32 / j.count.max(1) as f32).text(tf!(
                    "{} of {}",
                    j.at + 1,
                    j.count
                )),
            );
        }
        if let Some(e) = &self.family.refused {
            ui.colored_label(
                ui.visuals().error_fg_color,
                tf!("This is not a table of members: {}", e),
            );
        }
        ui.add_space(6.0);
        if self.settings.configurations.is_empty() {
            ui.weak(tr(
                "One model, many sizes: give the dimensions that change names in Edit ▸ \
                 Parameters, then list the members here, or open a table from a spreadsheet. \
                 Any member can be put into an assembly from this project's file.",
            ));
            return;
        }
        let several = self.bodies.iter().filter(|b| b.visible).count() > 1;
        let mut steps: std::collections::HashMap<u64, Vec<String>> = Default::default();
        for col in &cols {
            if let Column::Feature(id, _) = col {
                if let Some(b) = self.bodies.iter().find(|b| b.id == *id) {
                    steps
                        .entry(*id)
                        .or_insert_with(|| crate::model::history(&crate::model::whole_geometry(b)));
                }
            }
        }
        let space = ui.available_height()
            - if self.family.told.is_empty() {
                34.0
            } else {
                110.0
            };
        let pal = crate::ui::palette(ui.ctx());
        egui::ScrollArea::horizontal()
            .id_salt("family-wide")
            .show(ui, |ui| {
                ui.vertical(|ui| {
                    ui.spacing_mut().item_spacing = egui::vec2(6.0, 2.0);
                    // the heads
                    ui.horizontal(|ui| {
                        fixed(ui, 22.0, |_| {});
                        fixed(ui, NAME_WIDTH, |ui| {
                            ui.strong(tr("Member"));
                        });
                        for col in &cols {
                            fixed(ui, CELL_WIDTH, |ui| {
                                let text = match col {
                                    Column::Value(n) => n.clone(),
                                    Column::Feature(id, k) => {
                                        let step = steps.get(id).and_then(|s| s.get(*k));
                                        let step = step.map_or("?", |s| s.as_str());
                                        let of = self.bodies.iter().find(|b| b.id == *id);
                                        match of.filter(|_| several) {
                                            Some(b) => format!("{} · {step}", b.name),
                                            None => step.to_string(),
                                        }
                                    }
                                };
                                let w = CELL_WIDTH - 22.0;
                                ui.allocate_ui(egui::vec2(w, ROW_HEIGHT), |ui| {
                                    ui.add(
                                        egui::Label::new(egui::RichText::new(&text).strong())
                                            .truncate(),
                                    );
                                });
                                if ui
                                    .add(egui::Button::new("×").small().frame(false))
                                    .on_hover_text(tr("take the column out: all as the project is"))
                                    .clicked()
                                {
                                    asked.drop = Some(col.clone());
                                }
                            });
                        }
                    });
                    ui.separator();
                    // the project itself
                    ui.horizontal(|ui| {
                        fixed(ui, 22.0, |ui| {
                            if ui.radio(self.settings.active.is_none(), "").clicked() {
                                asked.activate = Some(None);
                            }
                        });
                        fixed(ui, NAME_WIDTH, |ui| {
                            ui.weak(tr("as the project is"));
                        });
                        for col in &cols {
                            fixed(ui, CELL_WIDTH, |ui| {
                                let base = match col {
                                    Column::Value(n) => self
                                        .settings
                                        .parameters
                                        .iter()
                                        .find(|(m, _)| m == n)
                                        .map_or("", |(_, e)| e.as_str()),
                                    Column::Feature(..) => tr("on"),
                                };
                                ui.add(
                                    egui::Label::new(egui::RichText::new(base).weak()).truncate(),
                                );
                            });
                        }
                    });
                    let count = self.settings.configurations.len();
                    egui::ScrollArea::vertical()
                        .id_salt("family-rows")
                        .max_height((space - 2.0 * ROW_HEIGHT).max(80.0))
                        .auto_shrink([true, true])
                        .show_rows(ui, ROW_HEIGHT, count, |ui, shown| {
                            for k in shown {
                                self.family_row(ui, k, &cols, pal.accent, asked);
                            }
                        });
                });
            });
        let faults = family::faults(&self.settings);
        if let Some((k, name, why)) = faults.first() {
            let member = &self.settings.configurations[*k].name;
            ui.colored_label(
                ui.visuals().error_fg_color,
                format!("{member} · {name}: {}", crate::i18n::tr_said(why)),
            );
        } else {
            ui.weak(tr(
                "An empty cell is as in the project. A cell may be an expression of parameters.",
            ));
        }
        if !self.family.told.is_empty() {
            let bad = self.family.told.iter().filter(|t| t.is_err()).count();
            ui.separator();
            ui.label(tf!(
                "{} members written, {} not",
                self.family.told.len() - bad,
                bad
            ));
            egui::ScrollArea::vertical()
                .id_salt("family-told")
                .max_height(70.0)
                .auto_shrink([false, true])
                .show(ui, |ui| {
                    // (what went wrong first)
                    for t in self.family.told.iter().filter_map(|t| t.as_ref().err()) {
                        ui.colored_label(ui.visuals().error_fg_color, t);
                    }
                    for t in self.family.told.iter().flatten() {
                        ui.weak(t);
                    }
                });
        }
    }

    /// Row `k` of the table.
    fn family_row(
        &mut self,
        ui: &mut egui::Ui,
        k: usize,
        cols: &[Column],
        accent: Color32,
        asked: &mut Asked,
    ) {
        let on = self.settings.active == Some(k);
        let worked = family::values(&self.settings, Some(k));
        let fault = worked.as_ref().err().cloned();
        let bases = self.settings.parameters.clone();
        ui.horizontal(|ui| {
            if on {
                let r = egui::Rect::from_min_size(
                    ui.cursor().min,
                    egui::vec2(ui.available_width(), ROW_HEIGHT),
                );
                ui.painter()
                    .rect_filled(r, 4.0, accent.gamma_multiply(0.16));
            }
            fixed(ui, 22.0, |ui| {
                if ui
                    .radio(on, "")
                    .on_hover_text(tr("show this member"))
                    .clicked()
                {
                    asked.activate = Some(Some(k));
                }
            });
            let c = &mut self.settings.configurations[k];
            fixed(ui, NAME_WIDTH, |ui| {
                asked.changed |= ui
                    .add(egui::TextEdit::singleline(&mut c.name).desired_width(NAME_WIDTH - 10.0))
                    .changed();
            });
            for col in cols {
                fixed(ui, CELL_WIDTH, |ui| match col {
                    Column::Value(name) => {
                        let mut text = family::cell(c, col).unwrap_or_default();
                        let row = bases.iter().position(|(n, _)| n == name);
                        let base = row.map_or("", |r| bases[r].1.as_str());
                        let bad = fault.as_ref().filter(|(r, _)| Some(*r) == row);
                        let mut edit = egui::TextEdit::singleline(&mut text)
                            .desired_width(CELL_WIDTH - 10.0)
                            .hint_text(base);
                        if bad.is_some() {
                            edit = edit.text_color(ui.visuals().error_fg_color);
                        }
                        let r = ui.add(edit);
                        if r.changed() {
                            family::set_cell(c, col, &text);
                            asked.changed = true;
                        }
                        let value = worked.as_ref().ok().and_then(|v| v.get(name));
                        match (bad, value) {
                            (Some((_, why)), _) => {
                                r.on_hover_text(crate::i18n::tr_said(why));
                            }
                            (_, Some(v)) if text.trim().parse::<f64>().is_err() => {
                                r.on_hover_text(format!("= {}", crate::expr::show(*v)));
                            }
                            _ => {}
                        }
                    }
                    Column::Feature(..) => {
                        let mut has = family::cell(c, col).as_deref() != Some("off");
                        if ui.checkbox(&mut has, "").changed() {
                            family::set_cell(c, col, if has { "on" } else { "off" });
                            asked.features = true;
                        }
                    }
                });
            }
            if ui
                .add(egui::Button::new("+").small())
                .on_hover_text(tr("another member like this one"))
                .clicked()
            {
                asked.copy_of = Some(k);
            }
            if ui
                .add(egui::Button::new("×").small())
                .on_hover_text(tr("Remove"))
                .clicked()
            {
                asked.gone = Some(k);
            }
        });
    }

    /// What can be a column still: parameters, and features of the shown bodies.
    fn family_columns_menu(&self, ui: &mut egui::Ui, cols: &[Column], asked: &mut Asked) {
        let mut any = false;
        egui::ScrollArea::vertical()
            .max_height(420.0)
            .show(ui, |ui| {
                for (n, _) in &self.settings.parameters {
                    let col = Column::Value(n.clone());
                    if !cols.contains(&col) {
                        any = true;
                        if ui.button(n.as_str()).clicked() {
                            asked.add = Some(col);
                            ui.close();
                        }
                    }
                }
                let first = crate::assembly::leaders(&self.bodies);
                let shown = self
                    .bodies
                    .iter()
                    .filter(|b| b.visible && first.contains(&b.id));
                let mut headed = false;
                for b in shown {
                    let steps = crate::model::history(&crate::model::whole_geometry(b));
                    for (k, step) in steps.iter().enumerate().skip(1) {
                        let col = Column::Feature(b.id, k);
                        if cols.contains(&col) {
                            continue;
                        }
                        if !headed {
                            ui.separator();
                            ui.weak(tr("Features some members do not have:"));
                            headed = true;
                        }
                        any = true;
                        if ui.button(format!("{} · {step}", b.name)).clicked() {
                            asked.add = Some(col);
                            ui.close();
                        }
                    }
                }
            });
        if !any {
            ui.weak(tr("No parameters yet."));
        }
    }

    fn family_asked(&mut self, ctx: &egui::Context, asked: Asked) {
        let s = &mut self.settings;
        let mut again = asked.features;
        let mut changed = asked.changed || asked.features;
        let mut activate = asked.activate;
        if asked.new || asked.copy_of.is_some() {
            let last = s.configurations.len().checked_sub(1);
            let from = asked
                .copy_of
                .or(last)
                .map(|k| (k, s.configurations[k].clone()));
            let (at, mut c) = from.map_or((0, Default::default()), |(k, c)| (k + 1, c));
            let like = match c.name.as_str() {
                "" => tf!("Configuration {}", 1),
                n => n.to_string(),
            };
            c.name = family::free_name(s, &like);
            s.configurations.insert(at, c);
            activate = Some(Some(at));
        }
        if let Some(col) = &asked.add {
            // a parameter as it is now in all of them; a feature left out of the one shown
            match col {
                Column::Value(n) => {
                    let base = s.parameters.iter().find(|(m, _)| m == n);
                    let base = base.map_or("0".to_string(), |(_, e)| e.clone());
                    for c in &mut s.configurations {
                        family::set_cell(c, col, &base);
                    }
                }
                Column::Feature(..) => {
                    let k = s.active.unwrap_or(s.configurations.len() - 1);
                    family::set_cell(&mut s.configurations[k], col, "off");
                    again = true;
                }
            }
            changed = true;
        }
        if let Some(col) = &asked.drop {
            family::drop_column(s, col);
            changed = true;
            again = true;
        }
        if let Some(k) = asked.gone {
            s.configurations.remove(k);
            changed = true;
            match s.active {
                Some(a) if a == k => activate = Some(None),
                Some(a) if a > k => s.active = Some(a - 1),
                _ => {}
            }
        }
        if let Some(k) = activate.or(again.then_some(s.active)) {
            self.activate_configuration(k);
            changed = true;
        }
        if changed {
            self.dirty = true;
            self.edit_started = true;
            self.apply_parameters();
        }
        if asked.paste {
            self.family.pasting = true;
            ctx.send_viewport_cmd(egui::ViewportCommand::RequestPaste);
        }
        if asked.open_file {
            if let Some(path) = rfd::FileDialog::new()
                .add_filter(tr("Table"), &["csv", "tsv", "txt"])
                .pick_file()
            {
                self.open_family(&path);
            }
        }
        if asked.save_file {
            if let Some(path) = rfd::FileDialog::new()
                .add_filter("CSV", &["csv"])
                .set_file_name("family.csv")
                .save_file()
            {
                // (as the spreadsheets of the language want it)
                let comma = crate::i18n::turkish();
                let sep = if comma { ';' } else { ',' };
                let text = family::to_text(&self.settings, &self.bodies, sep, comma);
                self.status = match std::fs::write(&path, format!("\u{feff}{text}")) {
                    Ok(()) => tf!("Saved {}", path.display()),
                    Err(e) => tf!("Save failed: {}", e),
                };
            }
        }
        if let Some(ext) = asked.write {
            let stem = self.path.as_ref().and_then(|p| p.file_stem());
            let stem = stem.map_or("part".into(), |s| s.to_string_lossy());
            if let Some(path) = rfd::FileDialog::new()
                .set_title(tr("The members are named after this file"))
                .add_filter(ext, &[ext])
                .set_file_name(format!("{stem}.{ext}"))
                .save_file()
            {
                self.write_family(path.with_extension(ext));
            }
        }
    }

    /// The family of the table in the file `path`.
    pub(super) fn open_family(&mut self, path: &std::path::Path) {
        match std::fs::read(path) {
            // (spreadsheets write other letters than UTF-8 still, rarely in a table of sizes)
            Ok(bytes) => self.take_family(&String::from_utf8_lossy(&bytes)),
            Err(e) => self.status = tf!("Open failed: {}", e),
        }
    }

    fn take_family(&mut self, text: &str) {
        let took = family::take_csv(&mut self.settings, &self.bodies, text);
        self.family.refused = took.as_ref().err().cloned();
        self.family.told.clear();
        if let Ok(n) = took {
            let k = self.settings.active.or(Some(0));
            self.activate_configuration(k);
            self.edit_started = true;
            self.status = tf!("A family of {} members", n);
        }
    }

    /// Every member written beside `path`, in the background.
    pub(super) fn write_family(&mut self, path: std::path::PathBuf) {
        self.settle_components();
        let (tx, said) = std::sync::mpsc::channel();
        let (bodies, settings) = (self.bodies.clone(), self.settings.clone());
        let count = settings.configurations.len();
        std::thread::spawn(move || {
            let done = crate::cli::write_members(&bodies, &settings, &path, false, |k| {
                let _ = tx.send(Said::At(k));
            });
            let _ = tx.send(Said::Done(done));
        });
        self.family.told.clear();
        self.family.job = Some(Writing { said, at: 0, count });
    }

    /// What the members being written say.
    fn family_written(&mut self, ctx: &egui::Context) {
        use std::sync::mpsc::TryRecvError;
        let Some(job) = &mut self.family.job else {
            return;
        };
        loop {
            match job.said.try_recv() {
                Ok(Said::At(k)) => job.at = k,
                Ok(Said::Done(told)) => {
                    let bad = told.iter().filter(|t| t.is_err()).count();
                    self.status = tf!("{} members written, {} not", told.len() - bad, bad);
                    self.family.told = told;
                    self.family.job = None;
                    return;
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    self.status = tr("the writing stopped").into();
                    self.family.job = None;
                    return;
                }
            }
        }
        ctx.request_repaint_after(std::time::Duration::from_millis(80));
    }
}

/// The sizes of ISO 4017 screws and some lengths, for the sample.
const BOLTS: &str = "\
Member,d,L,k,s,Hex bolt #3
M5x16,5,16,3.5,8,off
M6x20,6,20,4,10,off
M8x25,8,25,5.3,13,off
M8x40,8,40,5.3,13,off
M10x40,10,40,6.4,16,off
M10x40 drilled,10,40,6.4,16,on
M12x50,12,50,7.5,18,off
M16x70,16,70,10,24,off
M20x80,20,80,12.5,30,off
";

impl NurbixApp {
    /// A closed outline of lines whose points are given by expressions.
    fn outline(&self, plane: SketchPlane, points: &[(&str, &str)]) -> SketchData {
        use nurbix_solver::Constraint as C;
        let vars = crate::expr::eval_table(&self.settings.parameters).unwrap_or_default();
        let mut d = SketchData::new(plane);
        let o = d.sk.add_point(0.0, 0.0);
        d.sk.add_constraint(C::Fixed(o, [0.0, 0.0]));
        let at = |e: &str| crate::expr::eval(e, &vars).unwrap_or_default();
        let mut ends = Vec::new();
        for (x, y) in points {
            let p = d.sk.add_point(at(x), at(y));
            for (c, e) in [
                (C::HorizontalDistance(o, p, at(x)), x),
                (C::VerticalDistance(o, p, at(y)), y),
            ] {
                let i = d.sk.add_constraint(c);
                d.sk.set_expr(i, Some(e.to_string()));
            }
            ends.push(p);
        }
        for k in 0..ends.len() {
            d.sk.add_line(ends[k], ends[(k + 1) % ends.len()]);
        }
        d
    }

    /// The features that come with the program, as projects (how their files are made): `kind`
    /// is the file's name.
    pub(super) fn own_sample(&mut self, kind: &str) {
        use crate::own::{Recipe, Role};
        use nurbix_solver::Constraint as C;
        let set = |app: &mut Self, rows: &[(&str, &str)]| {
            let rows = rows.iter().map(|(n, e)| (n.to_string(), e.to_string()));
            app.settings.parameters = rows.collect();
        };
        let turned = SketchOp::Revolve {
            axis: nurbix_brep::ProfileAxis::Y,
            angle: 360.0,
        };
        let sketched = |data: SketchData, op: SketchOp| Geometry::Sketch {
            data: Arc::new(data),
            op,
        };
        let rule = |name: &str, holds: &str, advice: &str| crate::rules::Rule {
            name: name.into(),
            holds: holds.into(),
            advice: advice.into(),
            mild: false,
        };
        let (about, sizes): (&str, &str) = match kind {
            "standoff" => {
                set(
                    self,
                    &[
                        ("d", "7"),
                        ("hole", "2.5"),
                        ("h", "8"),
                        ("deep", "min(h, 3 * hole)"),
                    ],
                );
                let post = [("0", "0"), ("d / 2", "0"), ("d / 2", "h"), ("0", "h")];
                let bore = [
                    ("0", "h - deep"),
                    ("hole / 2", "h - deep"),
                    ("hole / 2", "h + 1"),
                    ("0", "h + 1"),
                ];
                for (points, name, role) in [(&post, "Post", Role::Add), (&bore, "Bore", Role::Cut)]
                {
                    let data = self.outline(SketchPlane::Xz, points);
                    let id = self.add(sketched(data, turned), [0.0; 3]);
                    self.own_role(id, name, role);
                }
                self.settings.rules = vec![rule(
                    "Wall round the hole",
                    "(d - hole) / 2 >= 0.8",
                    "Make the post thicker or the hole smaller",
                )];
                (
                    "A post for a circuit board, its hole for a screw that cuts its own thread",
                    "name,d,hole,h\nM2,5,1.6,6\nM2.5,6,2.1,6\nM3,7,2.5,8\nM4,9,3.3,10\nM5,11,4.2,12\n",
                )
            }
            "keyhole" => {
                set(
                    self,
                    &[
                        ("head", "9"),
                        ("shank", "4.5"),
                        ("run", "11"),
                        ("material", "5"),
                    ],
                );
                let mut data = SketchData::new(SketchPlane::Xy);
                let o = data.sk.add_point(0.0, 0.0);
                data.sk.add_constraint(C::Fixed(o, [0.0, 0.0]));
                let round = data.sk.add_circle(o, 4.5);
                let i = data.sk.add_constraint(C::Radius(round, 4.5));
                data.sk.set_expr(i, Some("head / 2".into()));
                let head = self.add(
                    sketched(data, SketchOp::Extrude { depth: -7.0 }),
                    [0.0, 0.0, 1.0],
                );
                // the slot, round at its end
                let mut data = SketchData::new(SketchPlane::Xy);
                let o = data.sk.add_point(0.0, 0.0);
                data.sk.add_constraint(C::Fixed(o, [0.0, 0.0]));
                let at = [
                    ("-shank / 2", "0", -2.25, 0.0),
                    ("shank / 2", "0", 2.25, 0.0),
                    ("shank / 2", "run", 2.25, 11.0),
                    ("-shank / 2", "run", -2.25, 11.0),
                    ("0", "run", 0.0, 11.0),
                ];
                let mut p = Vec::new();
                for (ex, ey, x, y) in at {
                    let q = data.sk.add_point(x, y);
                    for (c, e) in [
                        (C::HorizontalDistance(o, q, x), ex),
                        (C::VerticalDistance(o, q, y), ey),
                    ] {
                        let i = data.sk.add_constraint(c);
                        data.sk.set_expr(i, Some(e.into()));
                    }
                    p.push(q);
                }
                data.sk.add_line(p[3], p[0]);
                data.sk.add_line(p[0], p[1]);
                data.sk.add_line(p[1], p[2]);
                data.sk.add_arc(p[4], p[2], p[3]);
                let slot = self.add(
                    sketched(data, SketchOp::Extrude { depth: -7.0 }),
                    [0.0, 0.0, 1.0],
                );
                for (id, name) in [(head, "Head"), (slot, "Slot")] {
                    self.own_role(id, name, Role::Cut);
                    self.settings.bindings.push(crate::doc::Binding {
                        body: id,
                        at: vec![0],
                        field: "Depth".into(),
                        expr: "-(material + 2)".into(),
                    });
                }
                self.settings.rules = vec![
                    rule(
                        "The screw is held",
                        "head >= shank + 2",
                        "The slot has to be narrower than the screw's head",
                    ),
                    rule(
                        "The head goes past",
                        "run >= head / 2 + shank / 2",
                        "Make the slot longer",
                    ),
                ];
                (
                    "A keyhole through a wall, to hang it on a screw: the head goes in, the shank along Y",
                    "name,head,shank,run\nM3,6.5,3.4,8\nM4,9,4.5,11\nM5,11,5.5,13\nM6,13,6.6,16\n",
                )
            }
            _ => {
                set(
                    self,
                    &[
                        ("inner", "28"),
                        ("cord", "2"),
                        ("material", "10"),
                        ("wide", "1.35 * cord"),
                        ("deep", "0.75 * cord"),
                        ("outer", "inner + 2 * cord"),
                    ],
                );
                let data = self.outline(
                    SketchPlane::Xz,
                    &[
                        ("outer / 2 - wide", "-deep"),
                        ("outer / 2", "-deep"),
                        ("outer / 2", "1"),
                        ("outer / 2 - wide", "1"),
                    ],
                );
                let id = self.add(sketched(data, turned), [0.0; 3]);
                self.own_role(id, "Groove", Role::Cut);
                self.settings.rules = vec![rule(
                    "Floor under the groove",
                    "material - deep >= 1",
                    "Take a thinner cord or a thicker plate",
                )];
                (
                    "A groove in a flat face for an O-ring pressed from inside: 25% squeeze, the ring lying at the outer wall",
                    "name,inner,cord\n20x2,20,2\n28x2,28,2\n30x3,30,3\n40x3,40,3\n50x4,50,4\n",
                )
            }
        };
        let recipe = self.settings.feature.get_or_insert_with(Recipe::default);
        recipe.about = about.into();
        self.apply_parameters();
        self.take_family(sizes);
        self.activate_configuration(None);
    }

    fn own_role(&mut self, id: u64, name: &str, role: crate::own::Role) {
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
            b.name = name.into();
        }
        let recipe = self.settings.feature.get_or_insert_with(Default::default);
        recipe.roles.push((id, role));
    }

    /// The sample of a family: a hexagon bolt, its sizes in a table.
    pub(super) fn hex_bolt(&mut self) {
        use nurbix_solver::Constraint as C;
        let rows = [
            ("d", "8"),
            ("L", "40"),
            ("k", "5.3"),
            ("s", "13"),
            ("corner", "s / 2 / cos(30)"),
            ("top", "0.475 * s"),
            ("c", "d / 10"),
        ];
        self.settings.parameters = rows.map(|(n, e)| (n.into(), e.into())).to_vec();
        let half = "corner / 2";
        let hexagon = self.outline(
            SketchPlane::Xy,
            &[
                ("corner", "0"),
                (half, "s / 2"),
                ("-corner / 2", "s / 2"),
                ("-corner", "0"),
                ("-corner / 2", "-s / 2"),
                (half, "-s / 2"),
            ],
        );
        let turned = || SketchOp::Revolve {
            axis: nurbix_brep::ProfileAxis::Y,
            angle: 360.0,
        };
        let sketched = |data: SketchData, op: SketchOp| Geometry::Sketch {
            data: Arc::new(data),
            op,
        };
        let head = self.add(
            sketched(hexagon, SketchOp::Extrude { depth: 5.3 }),
            [0.0; 3],
        );
        // the corners of the head taken off by a cone of 30°
        let wide = "(1.01 * corner)";
        let low = "(k - (1.01 * corner - top) * tan(30))";
        let cone = self.outline(
            SketchPlane::Xz,
            &[
                ("0", "0"),
                (wide, "0"),
                (wide, low),
                ("top", "k"),
                ("0", "k"),
            ],
        );
        let cone = self.add(sketched(cone, turned()), [0.0; 3]);
        // (it begins in the head: the two meet in no common face)
        let shank = self.outline(
            SketchPlane::Xz,
            &[
                ("0", "k / 2"),
                ("d / 2", "k / 2"),
                ("d / 2", "c - L"),
                ("d / 2 - c", "-L"),
                ("0", "-L"),
            ],
        );
        let shank = self.add(sketched(shank, turned()), [0.0; 3]);
        // a hole for a split pin, which few of them have
        let mut pin = SketchData::new(SketchPlane::Xz);
        let o = pin.sk.add_point(0.0, 0.0);
        let p = pin.sk.add_point(0.0, -35.0);
        let round = pin.sk.add_circle(p, 1.0);
        pin.sk.add_constraint(C::Fixed(o, [0.0, 0.0]));
        for (c, e) in [
            (C::HorizontalDistance(o, p, 0.0), "0"),
            (C::VerticalDistance(o, p, -35.0), "0.6 * d - L"),
            (C::Radius(round, 1.0), "d / 8"),
        ] {
            let i = pin.sk.add_constraint(c);
            pin.sk.set_expr(i, Some(e.into()));
        }
        let pin = self.add(sketched(pin, SketchOp::Extrude { depth: 28.0 }), [0.0; 3]);
        let bind = |body: u64, field: &str, expr: &str| crate::doc::Binding {
            body,
            at: vec![0],
            field: field.into(),
            expr: expr.into(),
        };
        self.settings.bindings.push(bind(head, "Depth", "k"));
        self.settings.bindings.push(bind(pin, "Depth", "20 + d"));
        let y = self.bodies.iter_mut().find(|b| b.id == pin);
        if let Some(b) = y {
            b.pos = [0.0, 20.0, 0.0];
        }
        self.apply_parameters();
        self.combine(head, cone, BoolOp::Intersect);
        let last = |app: &Self| app.bodies.last().map_or(0, |b| b.id);
        let id = last(self);
        self.combine(id, shank, BoolOp::Union);
        let id = last(self);
        self.combine(id, pin, BoolOp::Subtract);
        if let Some(b) = self.bodies.last_mut() {
            b.name = "Hex bolt".into();
            b.density = 7.85e-3;
        }
        self.take_family(BOLTS);
        self.activate_configuration(Some(3));
    }
}
