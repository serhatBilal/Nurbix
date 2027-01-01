//! Named values, what they drive, and configurations.

use super::*;

impl NurbixApp {
    /// Works the parameters' values out (for the Parameters window and the sketcher), or the
    /// row that fails; the bodies are left as they are.
    pub(super) fn evaluate_parameters(&mut self) -> Option<std::collections::HashMap<String, f64>> {
        match crate::expr::eval_table(&self.settings.effective_parameters()) {
            Ok(v) => {
                self.param_error = None;
                self.param_values = v.clone();
                Some(v)
            }
            Err(e) => {
                self.param_error = Some(e);
                None
            }
        }
    }

    /// Works the parameters out and puts them where they are bound: body values and sketch
    /// dimensions with expressions (`params::drive`); the bodies changed are rebuilt. A failing
    /// row leaves everything as it was and is shown in Edit ▸ Parameters. Whether any body
    /// changed.
    pub(super) fn apply_parameters(&mut self) -> bool {
        let Some(vars) = self.evaluate_parameters() else {
            return false;
        };
        let rev = self.rev();
        let (any, failed) =
            crate::params::drive(&mut self.bodies, &self.settings.bindings, &vars, rev);
        if let Some(f) = failed.first() {
            self.status = tf!("Parameters: {}", f);
        }
        let any = any | crate::variant::drive(&mut self.bodies, &vars, &mut self.next_id);
        self.upload_pending |= any;
        any
    }

    /// Bodies whose position or rotation is bound and that were moved by something else (by
    /// hand, by a mate) go back to where the parameters say, once after every edit.
    pub(super) fn keep_places(&mut self) {
        let bound = self.settings.bindings.iter().any(|b| b.is_place());
        if !bound || self.placed == self.edits || self.param_error.is_some() {
            return;
        }
        self.placed = self.edits;
        let (moved, failed) = crate::params::drive_places(
            &mut self.bodies,
            &self.settings.bindings,
            &self.param_values,
        );
        if let Some(f) = failed.first() {
            self.status = tf!("Parameters: {}", f);
        } else if moved {
            self.status =
                tr("The body stands where the parameters say: free its position to move it").into();
        }
        self.upload_pending |= moved;
    }

    /// The Parameters window: name, expression and value of each, the values bound to them.
    /// A name changed is changed in every expression of the project when its field is left.
    pub(super) fn parameters_ui(&mut self, ctx: &egui::Context) {
        if !self.params_open {
            return;
        }
        let mut open = true;
        let mut changed = false;
        let mut gone_row = None;
        let mut raise_row = None;
        let mut gone_bind = None;
        let mut renamed: Option<(String, String)> = None;
        // each shown body's name, history steps and sketch tools' places, to say where a bound
        // value is; bodies hidden (taken into a boolean) are only counted
        struct Shown {
            name: String,
            steps: Vec<String>,
            tools: Vec<Vec<u32>>,
        }
        // (of the bodies that are one part in several components, the first)
        let first: std::collections::HashSet<u64> = crate::assembly::leaders(&self.bodies);
        // (where one stands is its own)
        let placed: std::collections::HashSet<u64> = (self.settings.bindings.iter())
            .filter(|b| b.is_place())
            .map(|b| b.body)
            .collect();
        let shown: std::collections::HashMap<u64, Shown> = self
            .bodies
            .iter()
            .filter(|b| b.visible && (first.contains(&b.id) || placed.contains(&b.id)))
            .map(|b| {
                let shown = Shown {
                    name: b.name.clone(),
                    steps: crate::model::history(&b.geom),
                    tools: crate::params::sketch_tool_places(&b.geom),
                };
                (b.id, shown)
            })
            .collect();
        // every shown body's whole history, for the features a configuration leaves out
        let histories: Vec<(u64, String, Vec<String>)> = self
            .bodies
            .iter()
            .filter(|b| b.visible && first.contains(&b.id))
            .map(|b| {
                let whole = crate::model::whole_geometry(b);
                (b.id, b.name.clone(), crate::model::history(&whole))
            })
            .collect();
        let mut activate: Option<Option<usize>> = None;
        let mut gone_config = None;
        let mut resuppress = false;
        crate::ui::task_window(tr("Parameters"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.weak(tr(
                    "Each row may use the rows above it: + − * / ^, ( ), sin cos tan (degrees), \
                     asin acos atan, sqrt, abs, min, max, round, floor, ceil, pi.",
                ));
                // (a grid's columns are as wide as they were: a field in one never gets wider)
                let high = ui.spacing().interact_size.y;
                let wide = (ui.available_width() - 210.0).clamp(80.0, 260.0);
                egui::Grid::new("param_rows").num_columns(4).show(ui, |ui| {
                    ui.strong(tr("Name"));
                    ui.strong(tr("Expression"));
                    ui.strong(tr("Value"));
                    ui.end_row();
                    let rows = self.settings.parameters.len();
                    for (k, (name, text)) in self.settings.parameters.iter_mut().enumerate() {
                        let r = ui.add_sized([64.0, high], egui::TextEdit::singleline(name));
                        // the name as it was when its field was entered
                        let was_id = ui.make_persistent_id(("param_name", k));
                        if r.gained_focus() {
                            ui.data_mut(|d| d.insert_temp(was_id, name.clone()));
                        }
                        if r.lost_focus() {
                            if let Some(was) = ui.data_mut(|d| d.remove_temp::<String>(was_id)) {
                                if was != *name {
                                    renamed = Some((was, name.clone()));
                                }
                            }
                        }
                        changed |= r.changed();
                        changed |= ui
                            .add_sized([wide, high], egui::TextEdit::singleline(text))
                            .changed();
                        match (&self.param_error, self.param_values.get(name.as_str())) {
                            (Some((bad, why)), _) if *bad == k => {
                                ui.colored_label(Color32::LIGHT_RED, crate::i18n::tr_said(why));
                            }
                            (Some((bad, _)), _) if k > *bad => {
                                ui.weak("—");
                            }
                            (_, Some(v)) => {
                                ui.label(crate::expr::show(*v));
                            }
                            _ => {
                                ui.weak("—");
                            }
                        }
                        ui.horizontal(|ui| {
                            if k > 0
                                && ui
                                    .small_button("↑")
                                    .on_hover_text(tr("Move up"))
                                    .clicked()
                            {
                                raise_row = Some(k);
                            }
                            if ui.small_button("×").on_hover_text(tr("Remove")).clicked() {
                                gone_row = Some(k);
                            }
                        });
                        ui.end_row();
                    }
                    if rows == 0 {
                        ui.weak(tr("No parameters yet."));
                        ui.end_row();
                    }
                });
                if ui.button(tr("Add parameter")).clicked() {
                    let taken = |n: &str| self.settings.parameters.iter().any(|(p, _)| p == n);
                    let name = (1..)
                        .map(|n| format!("p{n}"))
                        .find(|n| !taken(n))
                        .unwrap_or_default();
                    self.settings.parameters.push((name, "0".into()));
                    changed = true;
                }
                ui.separator();
                if self.settings.bindings.is_empty() {
                    ui.weak(tr(
                        "Right click a value in Properties (a size, a depth, a fillet, a \
                         position) to drive it by an expression; sketch dimensions take one in the sketcher.",
                    ));
                } else {
                    ui.label(tr(
                        "Bound values (right click a value in Properties to bind one):",
                    ));
                    let mut hidden = 0;
                    for (k, b) in self.settings.bindings.iter().enumerate() {
                        let Some(body) = shown.get(&b.body) else {
                            hidden += usize::from(b.is_place() || first.contains(&b.body));
                            continue;
                        };
                        // the body itself, a step of its history, or one of its sketch tools
                        let place = match b.at.as_slice() {
                            [i] if *i as usize + 1 == body.steps.len() => String::new(),
                            [i] => body
                                .steps
                                .get(*i as usize)
                                .map(|s| format!(" · {s}"))
                                .unwrap_or_default(),
                            at => body
                                .tools
                                .iter()
                                .position(|t| t == at)
                                .map(|t| tf!(" · sketch tool #{}", t + 1))
                                .unwrap_or_default(),
                        };
                        ui.horizontal_wrapped(|ui| {
                            ui.label(format!(
                                "{}{place} · {} = {}",
                                body.name,
                                tr(&b.field),
                                b.expr
                            ));
                            if ui.small_button(tr("free")).clicked() {
                                gone_bind = Some(k);
                            }
                        });
                    }
                    if hidden > 0 {
                        ui.weak(tf!("and {} on hidden bodies", hidden));
                    }
                }
                ui.separator();
                ui.horizontal(|ui| {
                    ui.strong(tr("Configurations"));
                    if ui
                        .small_button(tr("As a table…"))
                        .on_hover_text(tr("all of them at once: a family of parts"))
                        .clicked()
                    {
                        self.family.open = true;
                    }
                });
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .radio(self.settings.active.is_none(), tr("as the table is"))
                        .clicked()
                    {
                        activate = Some(None);
                    }
                });
                for (k, c) in self.settings.configurations.iter_mut().enumerate() {
                    ui.horizontal_wrapped(|ui| {
                        if ui.radio(self.settings.active == Some(k), "").clicked() {
                            activate = Some(Some(k));
                        }
                        changed |= ui
                            .add(egui::TextEdit::singleline(&mut c.name).desired_width(120.0))
                            .changed();
                        if ui.small_button("×").on_hover_text(tr("Delete")).clicked() {
                            gone_config = Some(k);
                        }
                    });
                }
                if ui.button(tr("+ configuration")).clicked() {
                    let n = self.settings.configurations.len() + 1;
                    self.settings
                        .configurations
                        .push(crate::doc::Configuration {
                            name: tf!("Configuration {}", n),
                            ..Default::default()
                        });
                    activate = Some(Some(n - 1));
                }
                // the configuration in force: its values and the features it leaves out
                if let Some(k) = self.settings.active {
                    let names: Vec<String> = self
                        .settings
                        .parameters
                        .iter()
                        .map(|(n, _)| n.clone())
                        .collect();
                    let c = &mut self.settings.configurations[k];
                    ui.label(tf!("“{}”: other values", c.name));
                    egui::Grid::new("config_values")
                        .num_columns(2)
                        .show(ui, |ui| {
                            for name in &names {
                                let at = c.values.iter().position(|(n, _)| n == name);
                                let mut on = at.is_some();
                                if ui.checkbox(&mut on, name.as_str()).changed() {
                                    match at {
                                        Some(i) if !on => {
                                            c.values.remove(i);
                                        }
                                        None if on => {
                                            let base = self
                                                .settings
                                                .parameters
                                                .iter()
                                                .find(|(n, _)| n == name)
                                                .map_or("0".to_string(), |(_, e)| e.clone());
                                            c.values.push((name.clone(), base));
                                        }
                                        _ => {}
                                    }
                                    changed = true;
                                }
                                if let Some(i) = c.values.iter().position(|(n, _)| n == name) {
                                    changed |= ui
                                        .add_sized(
                                            [120.0, high],
                                            egui::TextEdit::singleline(&mut c.values[i].1),
                                        )
                                        .changed();
                                }
                                ui.end_row();
                            }
                        });
                    ui.label(tr("Features left out:"));
                    for (id, body, steps) in &histories {
                        for (i, step) in steps.iter().enumerate().skip(1) {
                            let at = c.suppressed.iter().position(|x| *x == (*id, i));
                            let mut on = at.is_some();
                            if ui.checkbox(&mut on, format!("{body} · {step}")).changed() {
                                match at {
                                    Some(j) => {
                                        c.suppressed.remove(j);
                                    }
                                    None => c.suppressed.push((*id, i)),
                                }
                                resuppress = true;
                            }
                        }
                    }
                }
            });
        if let Some(k) = gone_config {
            self.settings.configurations.remove(k);
            activate = match self.settings.active {
                Some(a) if a == k => Some(None),
                Some(a) if a > k => {
                    self.settings.active = Some(a - 1);
                    activate
                }
                _ => activate,
            };
            changed = true;
        }
        if let Some(k) = activate.or(resuppress.then_some(self.settings.active)) {
            self.activate_configuration(k);
            changed = true;
        }
        if let Some(k) = raise_row {
            self.settings.parameters.swap(k, k - 1);
            changed = true;
        }
        if let Some(k) = gone_row {
            self.settings.parameters.remove(k);
            changed = true;
        }
        if let Some(k) = gone_bind {
            self.settings.bindings.remove(k);
            changed = true;
        }
        // a new name, unique and a name, reaches every expression that used the old one
        if let Some((old, new)) = renamed {
            let unique = self
                .settings
                .parameters
                .iter()
                .filter(|(n, _)| *n == new)
                .count()
                == 1;
            if crate::expr::is_name(&old) && crate::expr::is_name(&new) && unique {
                crate::params::rename(
                    &mut self.settings.parameters,
                    &mut self.settings.bindings,
                    &mut self.settings.references,
                    &mut self.bodies,
                    &old,
                    &new,
                );
                if let Some(s) = self.sketch.as_mut() {
                    s.rename_parameter(&old, &new);
                }
                changed = true;
            }
        }
        // every change is an undo step: the parameters and the bodies they moved
        if changed {
            self.dirty = true;
            self.edit_started = true;
            self.apply_parameters();
        }
        self.params_open = open;
    }

    /// Puts configuration `k` in force (none: the parameter table as written, every feature):
    /// its features left out of the bodies, those of the one before put back, its values
    /// driving the parameters' bindings.
    pub(super) fn activate_configuration(&mut self, k: Option<usize>) {
        let rev = self.rev();
        crate::family::activate(&mut self.bodies, &mut self.settings, k, rev);
        self.dirty = true;
        self.upload_pending = true;
        self.apply_parameters();
        self.status = match self
            .settings
            .active
            .and_then(|k| self.settings.configurations.get(k))
        {
            Some(c) => tf!("Configuration: {}", c.name),
            None => tr("Parameters as the table has them").into(),
        };
    }
}
