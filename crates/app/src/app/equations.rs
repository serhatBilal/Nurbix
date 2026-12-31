//! Create ▸ Curves in space ▸ Equation curve: formulas in `t` for x, y and z, or for a radius,
//! an angle and a height, with values that are the curve's own or parameters of the project.

use super::NurbixApp;
use crate::derived::{Make, Wires};
use crate::doc::Binding;
use crate::equation::{Equation, RANGE, READY};
use crate::i18n::{tf, tr};
use crate::model::Geometry;
use eframe::egui;
use nurbix_brep::Xform;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

pub struct EquationTool {
    eq: Equation,
    /// Which of the ready ones it began as.
    ready: Option<usize>,
    /// The curve changed.
    edit: Option<u64>,
    /// The curve as it would be, for the formulas and values it was worked out for, where it
    /// stands; or what is wrong with them.
    drawn: Option<(Equation, Result<Vec<Vec3>, String>)>,
    at: Xform,
    /// To be brought into view once it is worked out.
    fit: bool,
}

impl EquationTool {
    pub(super) fn drawn(&self) -> impl Iterator<Item = Vec3> + '_ {
        let pts = self.drawn.as_ref().and_then(|d| d.1.as_ref().ok());
        pts.into_iter().flatten().map(|p| self.at.point(*p))
    }
}

impl NurbixApp {
    /// Opens the window for a new curve, or on the equation curve `edit`.
    pub(super) fn open_equation(&mut self, edit: Option<u64>) {
        let known = edit.and_then(|id| {
            let b = self.bodies.iter().find(|b| b.id == id)?;
            match &b.geom {
                Geometry::Linked {
                    make: Make::Wires(Wires::Equation(e)),
                    ..
                } => Some(((**e).clone(), b.world_xform())),
                _ => None,
            }
        });
        if edit.is_some() && known.is_none() {
            return;
        }
        let new = known.is_none();
        let (eq, at) = known.unwrap_or_else(|| (Equation::ready(0), Xform::IDENTITY));
        self.equation_tool = Some(EquationTool {
            eq,
            ready: new.then_some(0),
            edit,
            drawn: None,
            at,
            fit: new,
        });
    }

    pub(super) fn equation_ui(&mut self, ctx: &egui::Context) {
        if let Some(id) = self.equation_wanted.take() {
            self.open_equation(Some(id));
        }
        let Some(mut d) = self.equation_tool.take() else {
            return;
        };
        // what the names stand for: a parameter of the project, or a value of the curve's own
        let vars = crate::expr::eval_table(&self.settings.effective_parameters());
        let vars = vars.unwrap_or_default();
        let bound: HashMap<String, String> = (self.settings.bindings.iter())
            .filter(|x| Some(x.body) == d.edit && x.at == [0])
            .map(|x| (x.field.clone(), x.expr.clone()))
            .collect();
        let driven = |name: &str| -> Option<(String, f64)> {
            let expr = bound
                .get(name)
                .cloned()
                .or_else(|| vars.contains_key(name).then(|| name.to_string()))?;
            let v = crate::expr::eval(&expr, &vars).ok()?;
            Some((expr, v))
        };
        let (mut open, mut apply, mut fit) = (true, false, false);
        crate::ui::task_window(tr("Equation curve"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Begin with"));
                    let name = d.ready.map_or("…", |k| tr(READY[k].0));
                    egui::ComboBox::from_id_salt("equation_ready")
                        .selected_text(name)
                        .height(320.0)
                        .show_ui(ui, |ui| {
                            for (k, r) in READY.iter().enumerate() {
                                if ui
                                    .selectable_label(d.ready == Some(k), tr(r.0))
                                    .clicked()
                                {
                                    d.eq = Equation::ready(k);
                                    d.ready = Some(k);
                                    d.fit = true;
                                }
                            }
                        });
                });
                ui.horizontal_wrapped(|ui| {
                    ui.selectable_value(&mut d.eq.round, false, "x, y, z");
                    let round = tr("Radius, angle, height");
                    ui.selectable_value(&mut d.eq.round, true, round);
                });
                let names = match d.eq.round {
                    true => ["Radius", "Angle (°)", "z"],
                    false => ["x", "y", "z"],
                };
                egui::Grid::new("equation").num_columns(2).show(ui, |ui| {
                    for (name, text) in names.into_iter().zip(&mut d.eq.says) {
                        ui.label(tr(name));
                        let edit = egui::TextEdit::singleline(text)
                            .font(egui::TextStyle::Monospace)
                            .desired_width(f32::INFINITY);
                        ui.add(edit);
                        ui.end_row();
                    }
                });
                d.eq.settle(&[]);
                egui::Grid::new("equation_values")
                    .num_columns(2)
                    .show(ui, |ui| {
                        let own = d.eq.values.iter_mut().map(|(n, v)| (n.clone(), v));
                        let range = [&mut d.eq.from, &mut d.eq.to];
                        let range = RANGE.into_iter().map(String::from).zip(range);
                        for (name, v) in range.chain(own) {
                            ui.label(&name);
                            match driven(&name) {
                                Some((expr, now)) => {
                                    *v = now;
                                    let now = crate::expr::show(now);
                                    ui.weak(format!("{expr} = {now}"))
                                        .on_hover_text(tr("A parameter of the project"));
                                }
                                None => {
                                    ui.add(egui::DragValue::new(v).speed(0.05).max_decimals(6));
                                }
                            }
                            ui.end_row();
                        }
                    });
                if d.drawn.as_ref().is_none_or(|w| w.0 != d.eq) {
                    let made = d.eq.sketched();
                    fit |= made.is_ok() && d.fit;
                    d.drawn = Some((d.eq.clone(), made));
                }
                let wrong = d.drawn.as_ref().and_then(|w| w.1.as_ref().err());
                if let Some(why) = wrong {
                    let red = ui.visuals().error_fg_color;
                    ui.colored_label(red, crate::i18n::tr_said(why));
                }
                ui.weak(tr(
                    "t runs over its range; sin and cos take degrees, lengths are in millimetres. Any other name becomes a value of the curve, or the parameter of that name.",
                ));
                let text = tr(if d.edit.is_some() { "Apply" } else { "Make" });
                apply = ui
                    .add_enabled(wrong.is_none(), egui::Button::new(text))
                    .clicked();
            });
        // (a curve just chosen is brought into view; one being changed stays where it is)
        if fit {
            d.fit = false;
            let p = d.drawn().next().unwrap_or(Vec3::ZERO);
            let (lo, hi) = d.drawn().fold((p, p), |(lo, hi), p| {
                (
                    Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
                    Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
                )
            });
            if (hi - lo).length() > 1e-9 && self.bodies.is_empty() {
                self.camera.fit(lo, hi, self.view_aspect);
            }
        }
        if !apply {
            if open {
                self.equation_tool = Some(d);
            }
            return;
        }
        let bind: Vec<(String, String)> = (d.eq.values.iter())
            .filter_map(|(n, _)| Some((n.clone(), driven(n)?.0)))
            .collect();
        self.when_built(move |app| app.apply_equation(d, bind));
    }

    /// Makes the curve, or changes it; the window opens again where that cannot be.
    fn apply_equation(&mut self, d: EquationTool, bind: Vec<(String, String)>) {
        let make = Make::Wires(Wires::Equation(Box::new(d.eq.clone())));
        let edges = match make.part(&[]) {
            Ok(part) => part.wires.len(),
            Err(e) => {
                let name = tr("Equation curve");
                self.status = format!("{name}: {}", crate::i18n::tr_said(&e));
                self.equation_tool = Some(d);
                return;
            }
        };
        let geom = Geometry::Linked {
            from: Vec::new(),
            make,
        };
        let (before, settings) = (self.bodies.clone(), self.settings.clone());
        let id = match d.edit {
            Some(id) => {
                let rev = self.rev();
                let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) else {
                    return;
                };
                (b.geom, b.rev) = (geom, rev);
                id
            }
            None => {
                let id = self.add(geom, [0.0; 3]);
                let name = d.ready.map_or("Equation curve", |k| READY[k].0);
                self.rename(id, format!("{} {id}", tr(name)));
                id
            }
        };
        // names that are parameters follow them; names gone are let go of
        let kept = |f: &str| RANGE.contains(&f) || d.eq.values.iter().any(|v| v.0 == f);
        (self.settings.bindings).retain(|x| x.body != id || x.at != [0] || kept(&x.field));
        for (field, expr) in bind {
            let same = |x: &Binding| x.body == id && x.at == [0] && x.field == field;
            if !self.settings.bindings.iter().any(same) {
                self.settings.bindings.push(Binding {
                    body: id,
                    at: vec![0],
                    field,
                    expr,
                });
            }
        }
        self.selected = Some(id);
        self.selected_face = None;
        self.selected_edge = None;
        self.push_undo_with(before, settings);
        self.upload_pending = true;
        self.status = tf!("Equation curve made: {} edges", edges);
    }
}
