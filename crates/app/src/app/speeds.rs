//! CAM ▸ Cutting data: how fast a tool should run in a material, worked out for what one types
//! in; and the same for an operation of the machining job, in its window.

use super::NurbixApp;
use crate::i18n::{tf, tr, tr_said};
use crate::job::{Job, Op};
use crate::job_speeds::{line, load, runs, set, troubles, Cutting};
use crate::tooling::{num, ToolDef, ToolKind};
use eframe::egui::{self, RichText};
use nurbix_mesh::speeds::{data, deepest, Cut, Held, Material, Pace, MATERIALS};

/// The window where cutting data are worked out.
pub(super) struct SpeedsState {
    pub open: bool,
    cutting: Cutting,
    tool: ToolDef,
    wide: f64,
    deep: f64,
    steady: bool,
}

impl Default for SpeedsState {
    fn default() -> Self {
        SpeedsState {
            open: false,
            cutting: Cutting {
                material: "mild-steel".into(),
                ..Cutting::default()
            },
            tool: ToolDef {
                diameter: 10.0,
                ..ToolDef::default()
            },
            wide: 4.0,
            deep: 5.0,
            steady: false,
        }
    }
}

fn drag(v: &mut f64, most: f64) -> egui::DragValue<'_> {
    egui::DragValue::new(v)
        .speed(0.05)
        .range(0.0..=most)
        .max_decimals(3)
}

/// The name of a pace in the interface.
fn pace_name(p: Pace) -> &'static str {
    match p {
        Pace::Careful => "gently",
        Pace::Usual => "as usual",
        Pace::Hard => "hard",
    }
}

/// What is cut and how hard (rows of a grid).
pub(super) fn material_rows(ui: &mut egui::Ui, id: &str, c: &mut Cutting) {
    crate::ui::named(ui, tr("Material")).on_hover_text(tr(
        "What the part is made of: speeds, feeds and the power they take follow from it",
    ));
    let now = c.material();
    crate::ui::list(ui, id, 190.0)
        .selected_text(now.map_or(tr("not said"), |m| tr(m.name)))
        .show_ui(ui, |ui| {
            if ui.selectable_label(now.is_none(), tr("not said")).clicked() {
                c.material.clear();
            }
            for m in MATERIALS {
                let r = ui.selectable_label(Some(m) == now, tr(m.name));
                if r.on_hover_text(tr(m.like)).clicked() {
                    c.material = m.key.into();
                }
            }
        });
    ui.end_row();
    if now.is_none() {
        return;
    }
    crate::ui::named(ui, tr("Pace")).on_hover_text(tr(
        "Gently on a light machine, with a long tool or a part that gives way; hard on a stiff machine with plenty of coolant",
    ));
    let pace = c.pace();
    crate::ui::list(ui, &format!("{id}-pace"), 190.0)
        .selected_text(tr(pace_name(pace)))
        .show_ui(ui, |ui| {
            for p in Pace::ALL {
                if ui.selectable_label(pace == p, tr(pace_name(p))).clicked() {
                    c.pace = match p {
                        Pace::Usual => String::new(),
                        _ => p.key().into(),
                    };
                }
            }
        });
    ui.end_row();
}

/// What the machine can do (rows of a grid).
pub(super) fn limit_rows(ui: &mut egui::Ui, c: &mut Cutting) {
    let unknown = tr("0: not known");
    for (name, v, step, most) in [
        ("Fastest spindle (rpm)", &mut c.rpm, 100.0, 200_000.0),
        ("Fastest feed (mm/min)", &mut c.feed, 50.0, 200_000.0),
        ("Motor of the spindle (kW)", &mut c.power, 0.05, 500.0),
    ] {
        crate::ui::named(ui, tr(name)).on_hover_text(unknown);
        ui.add(
            egui::DragValue::new(v)
                .speed(step)
                .range(0.0..=most)
                .max_decimals(2),
        );
        ui.end_row();
    }
}

fn edge_name(hss: bool) -> &'static str {
    if hss {
        "high-speed steel"
    } else {
        "carbide"
    }
}

/// What a tool's edges are of, and how many it has (rows of a grid).
pub(super) fn edge_rows(ui: &mut egui::Ui, id: &str, t: &mut ToolDef) {
    crate::ui::named(ui, tr("Made of"));
    let mut hss = t.of_hss();
    crate::ui::list(ui, id, 150.0)
        .selected_text(tr(edge_name(hss)))
        .show_ui(ui, |ui| {
            for of in [false, true] {
                if ui
                    .selectable_value(&mut hss, of, tr(edge_name(of)))
                    .changed()
                {
                    t.hss = Some(hss);
                }
            }
        });
    ui.end_row();
    if t.kind.mills() {
        crate::ui::named(ui, tr("Teeth"));
        let mut n = t.cuts();
        if ui
            .add(egui::DragValue::new(&mut n).speed(0.05).range(1..=40))
            .changed()
        {
            t.teeth = n;
        }
        ui.end_row();
    }
}

/// Under an operation's feeds: what they ask of the tool and the machine, and a button that sets
/// them by the material.
pub(super) fn op_speeds(ui: &mut egui::Ui, job: &Job, op: &mut Op, said: &mut Option<String>) {
    let Some(t) = job.tools.iter().find(|t| t.number == op.tool) else {
        return;
    };
    let colours = crate::ui::palette(ui.ctx());
    let c = &job.cutting;
    ui.horizontal_wrapped(|ui| {
        let can = c.material().is_some() && runs(t).is_some();
        if ui
            .add_enabled(can, egui::Button::new(tr("By the material")))
            .on_hover_text(tr("Spindle and feeds as the material, the tool and the machine ask for them, and passes no deeper than suits the tool"))
            .on_disabled_hover_text(tr("Say under Work what the part is made of"))
            .clicked()
        {
            *said = Some(match set(op, t, c) {
                Ok(s) if s.is_empty() => String::new(),
                Ok(s) => s.iter().map(|s| tr_said(s)).collect::<Vec<_>>().join("; "),
                Err(e) => tr_said(&e),
            });
        }
    });
    if let Some(l) = load(op, t, c) {
        ui.label(
            RichText::new(line(&l, t.kind.mills()))
                .small()
                .color(colours.text_dim),
        );
    }
    for w in troubles(op, t, c) {
        ui.label(RichText::new(tr_said(&w)).small().color(colours.warn));
    }
}

impl NurbixApp {
    pub(super) fn speeds_ui(&mut self, ctx: &egui::Context) {
        if !self.speeds.open {
            return;
        }
        let library = self
            .tools
            .tools
            .get_or_insert_with(crate::tooling::load_library);
        let st = &mut self.speeds;
        let mut close = false;
        crate::ui::task_window(tr("Cutting data")).show(ctx, |ui| {
            egui::Grid::new("speeds-of").num_columns(2).show(ui, |ui| {
                material_rows(ui, "speeds-material", &mut st.cutting);
                crate::ui::named(ui, tr("Tool"));
                let takes = |t: &ToolDef| runs(t).is_some();
                crate::ui::list(ui, "speeds-tool", 190.0)
                    .selected_text(tr(st.tool.kind.label()))
                    .show_ui(ui, |ui| {
                        for k in ToolKind::ALL.into_iter().filter(|k| !matches!(k, ToolKind::VBit | ToolKind::Probe)) {
                            ui.selectable_value(&mut st.tool.kind, k, tr(k.label()));
                        }
                        ui.separator();
                        ui.weak(tr("from the library"));
                        for t in library.iter().filter(|t| takes(t)) {
                            if ui.selectable_label(false, t.told()).clicked() {
                                st.tool = t.clone();
                                (st.wide, st.deep) = (t.stepover * t.diameter, t.stepdown);
                            }
                        }
                    });
                ui.end_row();
                edge_rows(ui, "speeds-edge", &mut st.tool);
                let t = &mut st.tool;
                crate::ui::named(ui, tr("Diameter (mm)"));
                ui.add(drag(&mut t.diameter, 500.0));
                ui.end_row();
                match t.kind {
                    ToolKind::Bull => {
                        crate::ui::named(ui, tr("Corner radius (mm)"));
                        let most = 0.5 * t.diameter;
                        ui.add(drag(&mut t.corner, most));
                        ui.end_row();
                    }
                    ToolKind::Tap => {
                        crate::ui::named(ui, tr("Pitch (mm)"));
                        ui.add(drag(&mut t.pitch, 20.0));
                        ui.end_row();
                    }
                    _ => {}
                }
                if t.kind.mills() {
                    crate::ui::named(ui, tr("Sticks out (mm)")).on_hover_text(tr("0: not known"));
                    ui.add(drag(&mut t.reach, 1000.0));
                    ui.end_row();
                    crate::ui::named(ui, tr("Width of the cut (mm)"));
                    let most = t.diameter;
                    ui.add(drag(&mut st.wide, most));
                    ui.end_row();
                    crate::ui::named(ui, tr("Depth of the cut (mm)"));
                    ui.add(drag(&mut st.deep, 500.0));
                    ui.end_row();
                    ui.label("");
                    ui.checkbox(&mut st.steady, tr("Never wider than that")).on_hover_text(tr(
                        "A side pass or adaptive clearing, without corners that are cut with the whole width: the feed is then raised so that the chips keep their thickness",
                    ));
                    ui.end_row();
                }
                limit_rows(ui, &mut st.cutting);
            });
            ui.separator();
            result(ui, st);
            ui.separator();
            if ui.button(tr("Close")).clicked() {
                close = true;
            }
        });
        if close {
            self.speeds.open = false;
        }
    }
}

fn result(ui: &mut egui::Ui, st: &SpeedsState) {
    let colours = crate::ui::palette(ui.ctx());
    let Some((m, tool)): Option<(&Material, _)> = st.cutting.material().zip(runs(&st.tool)) else {
        ui.weak(tr("Say what is cut"));
        return;
    };
    let cut = Cut {
        wide: st.wide,
        deep: st.deep,
        steady: st.steady,
    };
    let d = match data(m, &tool, &cut, st.cutting.pace(), &st.cutting.limits()) {
        Ok(d) => d,
        Err(e) => {
            ui.label(RichText::new(tr_said(&e)).color(colours.warn));
            return;
        }
    };
    let places = |v: f64, n: i32| num((v * 10f64.powi(n)).round() / 10f64.powi(n));
    egui::Grid::new("speeds-are").num_columns(2).show(ui, |ui| {
        let mut row = |name: &str, said: String, strong: bool| {
            crate::ui::named(ui, tr(name));
            let text = RichText::new(said);
            ui.label(if strong { text.strong() } else { text });
            ui.end_row();
        };
        let mills = st.tool.kind.mills();
        row("Spindle (rpm)", places(d.rpm, 0), true);
        row("Feed (mm/min)", places(d.feed, 1), true);
        if mills {
            row("Plunge feed (mm/min)", places(d.plunge, 1), false);
        }
        row("Cutting speed (m/min)", places(d.load.speed, 1), false);
        let way = if mills { "A tooth (mm)" } else { "A turn (mm)" };
        row(way, places(d.load.tooth, 3), false);
        if d.load.removed > 0.0 {
            row("Removed (cm³/min)", places(d.load.removed, 1), false);
        }
        row("Power of the motor (kW)", places(d.load.power, 2), false);
        row("Torque (N·m)", places(d.load.torque, 2), false);
        if mills {
            row("Pushes the tool aside (N)", places(d.load.force, 0), false);
            row("The tool gives way (mm)", places(d.load.bend, 3), false);
            row(
                "As deep as suits it (mm)",
                places(deepest(m, &tool, st.wide), 1),
                false,
            );
        }
    });
    for h in &d.held {
        let said = match h {
            Held::Speed => "the spindle turns no faster",
            Held::Feed => "the machine goes no faster",
            Held::Power => "the motor is no stronger",
        };
        ui.label(RichText::new(tr_said(said)).small().color(colours.warn));
    }
    ui.label(RichText::new(tr("Moderate values to begin with, for sharp tools held short. The maker's own for the tool at hand come first.")).small().weak());
    ui.label(RichText::new(tf!("like {}", tr(m.like))).small().weak());
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::i18n::{has_turkish, table};

    #[test]
    fn what_is_said_of_speeds_has_its_turkish() {
        for m in MATERIALS {
            assert!(table().contains_key(m.name), "{}", m.name);
        }
        for p in Pace::ALL {
            assert!(table().contains_key(pace_name(p)));
        }
        for said in [
            "passes 1.5 mm deep, not 2",
            "the spindle turns no faster",
            "the machine goes no faster",
            "the motor is no stronger",
            "250 m/min is fast for the tool: about 90 suits it",
            "0.1 mm a tooth is much for the tool: about 0.05 suits it",
            "0.5 mm a turn is much for the tool: about 0.25 suits it",
            "the chips are so thin that the tool rubs more than it cuts",
            "passes 9 mm deep are much for the tool: about 4 suit it",
            "it takes 2.5 kW, and the motor has 1.5",
            "the spindle does not turn so fast",
            "the machine does not go so fast",
            "the tool gives way by about 0.2 mm: a shorter or thicker one, or a lighter cut",
        ] {
            assert!(has_turkish(said), "{said}");
        }
    }
}
