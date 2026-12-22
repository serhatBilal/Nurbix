//! What is read off the model: interference, draft, the bill of materials, PMI.

use super::*;

impl NurbixApp {
    /// What an interference check depends on: the visible bodies, their geometry revisions and
    /// placements.
    pub(super) fn bodies_fingerprint(&self) -> u64 {
        use std::hash::{Hash, Hasher};
        let mut h = std::collections::hash_map::DefaultHasher::new();
        for b in self.bodies.iter().filter(|b| b.visible) {
            (b.id, b.rev).hash(&mut h);
            let wx = b.world_xform();
            for v in
                wx.r.iter()
                    .flatten()
                    .chain([&wx.s, &wx.t.x, &wx.t.y, &wx.t.z])
            {
                v.to_bits().hash(&mut h);
            }
        }
        h.finish()
    }

    /// The Interference window: overlaps between the visible bodies, worked out on demand.
    pub(super) fn interference_ui(&mut self, ctx: &egui::Context) {
        if !self.interference_open {
            return;
        }
        let key = self.bodies_fingerprint();
        let names: std::collections::HashMap<u64, &str> = self
            .bodies
            .iter()
            .map(|b| (b.id, b.name.as_str()))
            .collect();
        let mut open = true;
        let mut check = false;
        let mut pick = self.clash_pick;
        crate::ui::task_window(tr("Interference"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    if ui.button(tr("Check")).clicked() {
                        check = true;
                    }
                    ui.label(match &self.clash {
                        None => "overlaps between the visible bodies".to_string(),
                        Some((_, r)) => {
                            tf!("{} bodies, {} overlapping pairs", r.bodies, r.clashes.len())
                        }
                    });
                });
                let Some((k, r)) = &self.clash else {
                    return;
                };
                if *k != key {
                    ui.colored_label(
                        Color32::from_rgb(230, 170, 60),
                        tr("The model changed since: check again."),
                    );
                }
                if r.clashes.is_empty() {
                    ui.label(tr("No interference."));
                }
                egui::ScrollArea::vertical()
                    .max_height(260.0)
                    .show(ui, |ui| {
                        for (i, c) in r.clashes.iter().enumerate() {
                            let name = |id: u64| names.get(&id).copied().unwrap_or("?");
                            let text =
                                format!("{} – {}: {:.3} mm\u{b3}", name(c.a), name(c.b), c.volume);
                            if ui.selectable_label(pick == Some(i), text).clicked() {
                                pick = (pick != Some(i)).then_some(i);
                            }
                        }
                    });
                if r.unjudged > 0 {
                    ui.label(tf!(
                        "{} pairs not judged (an open body, or too costly)",
                        r.unjudged
                    ));
                }
            });
        if check {
            self.when_built(|app| {
                refresh_cache(&app.bodies, &mut app.cache);
                let key = app.bodies_fingerprint();
                let (bodies, cache) = app.model_copy();
                app.run_task(tr("Interference").into(), &app.visible_ids(), move || {
                    let report = interferences(&bodies, &cache);
                    Box::new(move |app| {
                        app.status = match report.clashes.len() {
                            0 => tf!("No interference among {} bodies", report.bodies),
                            n => tf!("{} overlapping pairs among {} bodies", n, report.bodies),
                        };
                        app.clash = Some((key, report));
                        app.clash_pick = None;
                        app.upload_pending = true;
                    })
                });
            });
        }
        if pick != self.clash_pick {
            self.clash_pick = pick;
            self.upload_pending = true;
        }
        if !open {
            self.interference_open = false;
            self.upload_pending = true;
        }
    }

    /// The draft analysis' unit pull direction and minimum angle (degrees).
    pub(super) fn draft_params(&self) -> (nurbix_nurbs::Vec3, f64) {
        let d = PULLS[self.draft_pull.min(PULLS.len() - 1)].1;
        (nurbix_nurbs::Vec3::new(d[0], d[1], d[2]), self.draft_min)
    }

    /// What the draft colours and areas depend on: pull, minimum and the visible bodies'
    /// geometry revisions and placements.
    pub(super) fn draft_fingerprint(&self) -> u64 {
        use std::hash::{Hash, Hasher};
        let mut h = std::collections::hash_map::DefaultHasher::new();
        self.draft_pull.hash(&mut h);
        self.draft_min.to_bits().hash(&mut h);
        for b in self.bodies.iter().filter(|b| b.visible) {
            (b.id, b.rev).hash(&mut h);
            let wx = b.world_xform();
            for v in wx.r.iter().flatten().chain([&wx.s]) {
                v.to_bits().hash(&mut h);
            }
        }
        h.finish()
    }

    /// The draft analysis window: pull direction, minimum draft and the legend with the area
    /// of each class.
    pub(super) fn draft_ui(&mut self, ctx: &egui::Context) {
        if self.analysis != Analysis::Draft {
            return;
        }
        // (while bodies are built, the areas of before)
        let built = self.cache.holds(&self.bodies);
        let key = self.draft_fingerprint();
        let areas = match self.draft_areas {
            Some((k, a)) if k == key || !built => a,
            None if !built => Default::default(),
            _ => {
                let (pull, min) = self.draft_params();
                let a = draft_areas(&self.bodies, &self.cache, pull, min);
                self.draft_areas = Some((key, a));
                a
            }
        };
        let total = areas.iter().sum::<f64>().max(1e-300);
        let (mut pull, mut min) = (self.draft_pull, self.draft_min);
        let mut open = true;
        crate::ui::task_window(tr("Draft analysis"))
            .open(&mut open)
            .show(ctx, |ui| {
                egui::Grid::new("draft_params")
                    .num_columns(2)
                    .show(ui, |ui| {
                        ui.label(tr("Pull direction"));
                        egui::ComboBox::from_id_salt("draft_pull")
                            .selected_text(PULLS[pull].0)
                            .show_ui(ui, |ui| {
                                for (i, (label, _)) in PULLS.iter().enumerate() {
                                    ui.selectable_value(&mut pull, i, *label);
                                }
                            });
                        ui.end_row();
                        ui.label(tr("Minimum draft"));
                        ui.add(
                            egui::DragValue::new(&mut min)
                                .speed(0.1)
                                .range(0.0..=45.0)
                                .max_decimals(2)
                                .suffix("°"),
                        );
                        ui.end_row();
                    });
                ui.separator();
                for (i, label) in ["Positive draft", "Negative draft", "Needs draft"]
                    .iter()
                    .enumerate()
                {
                    ui.horizontal_wrapped(|ui| {
                        let (rect, _) =
                            ui.allocate_exact_size(egui::vec2(14.0, 14.0), Sense::hover());
                        let [r, g, b] = DRAFT_COLORS[i].map(|c| (c * 255.0) as u8);
                        ui.painter()
                            .rect_filled(rect, 2.0, Color32::from_rgb(r, g, b));
                        ui.label(format!("{}: {:.1} %", tr(label), 100.0 * areas[i] / total));
                    });
                }
            });
        if pull != self.draft_pull || min != self.draft_min {
            self.draft_pull = pull;
            self.draft_min = min;
            self.upload_pending = true;
        }
        if !open {
            self.analysis = Analysis::Off;
            self.upload_pending = true;
        }
    }

    pub(super) fn bom_ui(&mut self, ctx: &egui::Context) {
        if !self.bom_open {
            return;
        }
        let parts = self.bodies.assembly.comps.is_empty() || !self.bom_tree;
        let lines: Vec<(usize, BomLine)> = if parts {
            let lines = bom_lines(&self.bodies, |b| self.body_mass(b));
            lines.into_iter().map(|l| (0, l)).collect()
        } else {
            crate::model::bom_tree(&self.bodies, |b| self.body_mass(b))
        };
        let mut open = true;
        let mut save = false;
        crate::ui::task_window(tr("Bill of materials"))
            .open(&mut open)
            .floating(620.0, 360.0)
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
                egui::Grid::new("bom").striped(true).show(ui, |ui| {
                    for h in ["#", "Name", "Qty", "Material", "Unit mass", "Total"] {
                        ui.strong(tr(h));
                    }
                    ui.end_row();
                    for (i, (depth, l)) in lines.iter().enumerate() {
                        let num = |m: Option<f64>| m.map_or("-".into(), |m| format!("{m:.4}"));
                        ui.label((i + 1).to_string());
                        ui.horizontal(|ui| {
                            ui.add_space(*depth as f32 * 16.0);
                            ui.label(&l.name);
                        });
                        ui.label(l.qty.to_string());
                        ui.label(if l.density.is_nan() {
                            "-"
                        } else {
                            tr(material_name(l.density))
                        });
                        ui.label(num(l.unit_mass));
                        ui.label(num(l.total_mass()));
                        ui.end_row();
                    }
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
                save = ui.button(tr("Export CSV…")).clicked();
            });
        if save {
            if let Some(path) = rfd::FileDialog::new()
                .add_filter("CSV", &["csv"])
                .set_file_name("bom.csv")
                .save_file()
            {
                let material = |d| material_name(d).to_string();
                let csv = if parts {
                    let flat: Vec<BomLine> = lines.iter().map(|(_, l)| l.clone()).collect();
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
        self.bom_open = open;
    }

    /// The semantic PMI of a body (the selected one, else the first shown with PMI) by kind;
    /// picking an item lights up its faces, edges and callouts.
    pub(super) fn pmi_ui(&mut self, ctx: &egui::Context) {
        use nurbix_step::reader::SemanticKind as K;
        if !self.pmi_open {
            if self.pmi_pick.take().is_some() {
                self.upload_pending = true;
            }
            return;
        }
        let body = self
            .selected
            .filter(|id| self.pmi_shown.contains_key(id))
            .or_else(|| {
                self.bodies
                    .iter()
                    .find(|b| b.visible && self.pmi_shown.contains_key(&b.id))
                    .map(|b| b.id)
            });
        let mut open = true;
        let mut pick = self.pmi_pick;
        // beside the properties panel, clear of the model tree
        let screen = ctx.content_rect();
        egui::Window::new("PMI")
            .open(&mut open)
            .default_pos([screen.max.x - 680.0, screen.min.y + 40.0])
            .default_width(400.0)
            .default_height(440.0)
            .show(ctx, |ui| {
                let Some((id, p)) = body.and_then(|id| Some((id, self.pmi_shown.get(&id)?))) else {
                    ui.label(tr(
                        "No body with PMI: import an AP242 STEP file that carries it.",
                    ));
                    return;
                };
                let name = self
                    .bodies
                    .iter()
                    .find(|b| b.id == id)
                    .map_or("", |b| b.name.as_str());
                ui.label(tf!(
                    "{}: {} items, {} callouts",
                    name,
                    p.items.len(),
                    p.callouts.len()
                ));
                if let Some(u) = p.unit {
                    ui.weak(tf!("Values as the file gives them, in {}", u));
                }
                let changed = !matches!(
                    (self.cache.get(id).and_then(|b| b.part.as_ref()), &p.part),
                    (Some(a), Some(b)) if Arc::ptr_eq(a, b)
                );
                if changed || p.stale {
                    ui.weak(tr(
                        "The body has changed since import: its faces are not lit.",
                    ));
                }
                if p.items.is_empty() {
                    ui.weak(tr("No semantic PMI: the callouts are only drawn."));
                }
                ui.separator();
                egui::ScrollArea::vertical().show(ui, |ui| {
                    for (kind, title) in [
                        (K::Datum, "Datums"),
                        (K::DatumTarget, "Datum targets"),
                        (K::Dimension, "Dimensions"),
                        (K::Tolerance, "Geometric tolerances"),
                        (K::Note, "Notes"),
                    ] {
                        let rows: Vec<usize> = (0..p.items.len())
                            .filter(|&i| p.items[i].kind == kind)
                            .collect();
                        if rows.is_empty() {
                            continue;
                        }
                        egui::CollapsingHeader::new(format!("{} ({})", tr(title), rows.len()))
                            .default_open(kind != K::Note)
                            .show(ui, |ui| {
                                for i in rows {
                                    let it = &p.items[i];
                                    let on = pick == Some((id, i));
                                    let mut lines = it.text.lines();
                                    let mut label = lines.next().unwrap_or("").to_string();
                                    if lines.next().is_some() {
                                        label.push_str(" …");
                                    }
                                    let callouts: Vec<&str> = it
                                        .callouts
                                        .iter()
                                        .filter_map(|&c| p.callouts.get(c))
                                        .map(|c| c.name.as_str())
                                        .collect();
                                    let mut tip = it.text.clone();
                                    if !it.name.is_empty() {
                                        tip.push_str(&format!("\n({})", it.name));
                                    }
                                    tip.push_str(&tf!(
                                        "\n{} faces, {} edges/axes/points",
                                        it.faces.len(),
                                        it.marks.len()
                                    ));
                                    if !callouts.is_empty() {
                                        tip.push_str(&tf!("\nCallouts: {}", callouts.join(", ")));
                                    }
                                    if ui.selectable_label(on, label).on_hover_text(tip).clicked() {
                                        pick = if on { None } else { Some((id, i)) };
                                    }
                                }
                            });
                    }
                });
            });
        if !open {
            self.pmi_open = false;
            pick = None;
        }
        if pick != self.pmi_pick {
            self.pmi_pick = pick;
            self.upload_pending = true;
        }
    }
}
