//! The Drawing window's sheets: which one is open, its paper and scale, the bodies drawn and
//! the views on it.

use super::drawing::Preview;
use crate::i18n::{tf, tr};
use eframe::egui;
use nurbix_mesh::drawing::{
    Broken, Detail, Drawing, Drawn, Half, HiddenLines, Paper, Section, Setup, Shown, Side,
};

/// The scales offered: enlargements and reductions of ISO 5455.
const SCALES: [(f64, &str); 14] = [
    (50.0, "50:1"),
    (20.0, "20:1"),
    (10.0, "10:1"),
    (5.0, "5:1"),
    (2.0, "2:1"),
    (1.0, "1:1"),
    (0.5, "1:2"),
    (0.2, "1:5"),
    (0.1, "1:10"),
    (0.05, "1:20"),
    (0.02, "1:50"),
    (0.01, "1:100"),
    (0.005, "1:200"),
    (0.002, "1:500"),
];

/// Directions an auxiliary view can take from the model's view.
pub(super) struct Look {
    /// Square onto the selected planar face.
    pub face_dir: Option<[f64; 3]>,
    /// As the 3D view looks: along, and upwards.
    pub camera: ([f64; 3], [f64; 3]),
}

/// A view's name in the language of the interface ("Section A-A" keeps its letters).
pub(super) fn said(name: &str) -> String {
    match name.split_once(' ') {
        Some(("Section", l)) => tf!("Section {}", l),
        Some(("Detail", l)) => tf!("Detail {}", l),
        Some(("Auxiliary", l)) => tf!("Auxiliary {}", l),
        Some(("Broken", l)) => tf!("Broken {}", l),
        _ => tr(name).to_string(),
    }
}

/// What the sheet `k` is called.
pub(super) fn title(s: &Setup, k: usize) -> String {
    if s.name.trim().is_empty() {
        tf!("Sheet {}", k + 1)
    } else {
        s.name.trim().to_string()
    }
}

/// The sheets side by side, the open one marked; adding one and taking one away.
pub(super) fn sheet_tabs(ui: &mut egui::Ui, drawing: &mut Drawing, at: &mut usize) {
    *at = (*at).min(drawing.sheets.len() - 1);
    ui.horizontal_wrapped(|ui| {
        for (k, s) in drawing.sheets.iter().enumerate() {
            if ui.selectable_label(*at == k, title(s, k)).clicked() {
                *at = k;
            }
        }
        if ui
            .button("+")
            .on_hover_text(tr(
                "a new sheet, its paper, tolerances and title block as this one's",
            ))
            .clicked()
        {
            *at = drawing.add_sheet(*at);
        }
        if drawing.sheets.len() > 1
            && ui
                .button("×")
                .on_hover_text(tr("take this sheet away"))
                .clicked()
        {
            drawing.sheets.remove(*at);
            *at = (*at).min(drawing.sheets.len() - 1);
        }
    });
}

/// The open sheet's name, paper, scale, projection and bodies. `chosen` are the bodies
/// selected, `all` every body (number and name); `overfull`: the views run over the paper.
pub(super) fn format_ui(
    ui: &mut egui::Ui,
    drawing: &mut Drawing,
    at: usize,
    chosen: &[u64],
    all: &[(u64, String)],
    overfull: bool,
) {
    if !crate::ui::section(ui, tr("Sheet")) {
        return;
    }
    let s = &mut drawing.sheets[at];
    let hint = tf!("Sheet {}", at + 1);
    egui::Grid::new("drawing_sheet")
        .num_columns(2)
        .show(ui, |ui| {
            ui.label(tr("Name"));
            ui.add(
                egui::TextEdit::singleline(&mut s.name)
                    .hint_text(hint)
                    .desired_width(150.0),
            );
            ui.end_row();
            ui.label(tr("Paper"));
            ui.horizontal(|ui| {
                egui::ComboBox::from_id_salt("sheet_paper")
                    .selected_text(s.format.paper.name())
                    .width(76.0)
                    .show_ui(ui, |ui| {
                        for p in Paper::ALL {
                            ui.selectable_value(&mut s.format.paper, p, p.name());
                        }
                    });
                ui.checkbox(&mut s.format.portrait, tr("upright"));
            });
            ui.end_row();
            ui.label(tr("Scale"));
            scale_ui(
                ui,
                "sheet_scale",
                &mut s.format.scale,
                tr("the largest that fits"),
            );
            ui.end_row();
            ui.label(tr("Projection"));
            ui.horizontal(|ui| {
                ui.radio_value(&mut s.format.third_angle, false, tr("first angle"))
                    .on_hover_text(tr("ISO: the view from the left stands on the right"));
                ui.radio_value(&mut s.format.third_angle, true, tr("third angle"))
                    .on_hover_text(tr("ASME: the view from the left stands on the left"));
            });
            ui.end_row();
            ui.label(tr("Hidden lines"));
            let said = |h: HiddenLines| match h {
                HiddenLines::Usual => "as is usual",
                HiddenLines::Everywhere => "on every view",
                HiddenLines::Nowhere => "on none",
            };
            egui::ComboBox::from_id_salt("sheet-hidden")
                .selected_text(tr(said(s.format.hidden)))
                .show_ui(ui, |ui| {
                    for h in HiddenLines::ALL {
                        let r = ui.selectable_value(&mut s.format.hidden, h, tr(said(h)));
                        if h == HiddenLines::Usual {
                            r.on_hover_text(tr("on the sides of a single part, not on its isometric view nor on an assembly's sheet"));
                        }
                    }
                });
            ui.end_row();
            ui.label(tr("Bodies"));
            bodies_ui(ui, &mut s.bodies, chosen, all);
            ui.end_row();
        });
    if overfull {
        let warn = ui.visuals().warn_fg_color;
        ui.colored_label(
            warn,
            tr("The views do not fit the paper at this scale: a smaller scale, a larger paper or fewer views."),
        );
    }
}

/// A scale chosen from the list or typed ("1:4" is 0.25), or `none` of its own.
fn scale_ui(ui: &mut egui::Ui, id: &str, scale: &mut Option<f64>, none: &str) {
    ui.horizontal(|ui| {
        let shown = match scale {
            None => none.to_string(),
            Some(s) => nurbix_mesh::drawing::scale_label(*s),
        };
        egui::ComboBox::from_id_salt(id)
            .selected_text(shown)
            .show_ui(ui, |ui| {
                ui.selectable_value(scale, None, none);
                for (v, label) in SCALES {
                    ui.selectable_value(scale, Some(v), label);
                }
            });
        if let Some(s) = scale {
            ui.add(
                egui::DragValue::new(s)
                    .speed(0.01)
                    .range(0.0001..=1000.0)
                    .max_decimals(4),
            )
            .on_hover_text(tr("millimetres on the sheet for one of the model"));
        }
    });
}

/// Which bodies the sheet draws.
fn bodies_ui(
    ui: &mut egui::Ui,
    bodies: &mut Option<Vec<u64>>,
    chosen: &[u64],
    all: &[(u64, String)],
) {
    let shown = match bodies {
        None => tr("all visible").to_string(),
        Some(ids) => {
            let names: Vec<&str> = all
                .iter()
                .filter(|(id, _)| ids.contains(id))
                .map(|(_, n)| n.as_str())
                .collect();
            match names[..] {
                [] => tr("none").to_string(),
                [one] => one.to_string(),
                _ => tf!("{} bodies", names.len()),
            }
        }
    };
    ui.menu_button(shown, |ui| {
        if ui
            .selectable_label(bodies.is_none(), tr("all visible"))
            .clicked()
        {
            *bodies = None;
        }
        if ui
            .add_enabled(
                !chosen.is_empty(),
                egui::Button::new(tr("the selected ones")),
            )
            .clicked()
        {
            *bodies = Some(chosen.to_vec());
        }
        ui.separator();
        egui::ScrollArea::vertical()
            .max_height(260.0)
            .show(ui, |ui| {
                for (id, name) in all {
                    let was = bodies.as_ref().is_some_and(|b| b.contains(id));
                    let mut on = was;
                    ui.checkbox(&mut on, name);
                    if on != was {
                        let ids = bodies.get_or_insert_default();
                        if on {
                            ids.push(*id);
                        } else {
                            ids.retain(|x| x != id);
                        }
                    }
                }
            });
    });
}

/// The open sheet's views: adding one, setting each, taking it off.
pub(super) fn views_ui(ui: &mut egui::Ui, drawing: &mut Drawing, p: &mut Preview, look: &Look) {
    let at = p.at;
    if !crate::ui::section(ui, tr("Views")) {
        return;
    }
    let any_steps = !drawing.exploded.steps.is_empty();
    let letter = drawing.free_letter();
    // what a view can be taken from: one here first, then the ones of the other sheets
    let mut others: Vec<String> = Vec::new();
    let order = std::iter::once(at).chain((0..drawing.sheets.len()).filter(|k| *k != at));
    for k in order {
        for v in &drawing.sheets[k].views {
            let name = v.name();
            if !matches!(v.drawn, Drawn::Detail(_) | Drawn::Broken(_)) && !others.contains(&name) {
                others.push(name);
            }
        }
    }
    let s = &mut drawing.sheets[at];
    ui.menu_button(tr("+ Add a view"), |ui| {
        for side in Side::ALL {
            if s.view(side.name()).is_none() && ui.button(tr(side.name())).clicked() {
                s.views.push(Shown::side(side));
                ui.close();
            }
        }
        ui.separator();
        let first = others.first().cloned().unwrap_or_else(|| "Front".into());
        let cut = Side::of_name(&first)
            .filter(|s| s.flat())
            .unwrap_or_default();
        let (dir, up) = match look.face_dir {
            Some(d) => (d, None),
            None => (look.camera.0, Some(look.camera.1)),
        };
        for (label, hint, drawn) in [
            (
                tr("Section view"),
                tr("the model cut along a line of a view, the cut faces hatched"),
                Drawn::Section(Section {
                    of: cut,
                    ..Section::default()
                }),
            ),
            (
                tr("Detail view"),
                tr("a round piece of a view drawn larger"),
                Drawn::Detail(Detail {
                    of: first,
                    ..Detail::default()
                }),
            ),
            (
                tr("Auxiliary view"),
                tr("square onto the selected face, else as the 3D view looks"),
                Drawn::Auxiliary { dir, up },
            ),
            (
                tr("Broken view"),
                tr("a view with a band of its length taken out, its overall length still as it is"),
                Drawn::Broken(Broken {
                    of: cut,
                    ..Broken::default()
                }),
            ),
        ] {
            if ui.button(label).on_hover_text(hint).clicked() {
                s.views.push(Shown::new(&letter, drawn));
                ui.close();
            }
        }
    });
    let mut gone = None;
    for (i, v) in s.views.iter_mut().enumerate() {
        let name = v.name();
        ui.horizontal(|ui| {
            if ui
                .small_button("×")
                .on_hover_text(tr("take the view off the sheet"))
                .clicked()
            {
                gone = Some(i);
            }
            if let Drawn::Side(side) = &v.drawn {
                ui.label(said(&name));
                if side.flat() {
                    ui.vertical(|ui| super::openings::openings_ui(ui, v, p));
                } else {
                    scale_ui(ui, "scale-iso", &mut v.scale, tr("as it fits"));
                }
                return;
            }
            egui::CollapsingHeader::new(said(&name))
                .id_salt(("drawing-view", &name))
                .default_open(true)
                .show(ui, |ui| {
                    match &mut v.drawn {
                        Drawn::Side(_) => {}
                        Drawn::Section(c) => section_ui(ui, i, c),
                        Drawn::Detail(d) => detail_ui(ui, i, d, &others, &name),
                        Drawn::Auxiliary { dir, up } => auxiliary_ui(ui, dir, up, look),
                        Drawn::Broken(b) => broken_ui(ui, i, b),
                    }
                    if !matches!(v.drawn, Drawn::Detail(_)) {
                        ui.horizontal(|ui| {
                            ui.label(tr("Scale"));
                            let id = format!("scale-{name}");
                            scale_ui(ui, &id, &mut v.scale, tr("the sheet's"));
                        });
                    }
                });
        });
    }
    if let Some(i) = gone {
        s.remove_view(i);
    }
    if any_steps || s.exploded {
        let r = ui.checkbox(&mut s.exploded, tr("Taken apart"));
        if r.on_hover_text(tr(
            "the bodies as the steps of Assembly > Exploded view leave them",
        ))
        .changed()
        {
            // (what is taken apart is not measured, unless asked for)
            s.bare = s.exploded;
        }
    }
}

/// The view another is taken from, one of the flat ones.
fn side_ui(ui: &mut egui::Ui, id: (&str, usize), of: &mut Side) {
    ui.label(tr("Of the view"));
    egui::ComboBox::from_id_salt(id)
        .selected_text(tr(of.name()))
        .show_ui(ui, |ui| {
            for side in Side::ALL.into_iter().filter(|s| s.flat()) {
                ui.selectable_value(of, side, tr(side.name()));
            }
        });
}

/// The world axes a section of the view `of` is set along: that of its plane's place, and the
/// one along its line.
fn axes(s: &Section) -> (&'static str, &'static str) {
    let [across, up] = match s.of {
        Side::Top | Side::Bottom => ["X", "Y"],
        Side::Left | Side::Right => ["Y", "Z"],
        _ => ["X", "Z"],
    };
    if s.horizontal {
        (up, across)
    } else {
        (across, up)
    }
}

fn section_ui(ui: &mut egui::Ui, i: usize, s: &mut Section) {
    ui.horizontal(|ui| side_ui(ui, ("section-of", i), &mut s.of));
    ui.horizontal_wrapped(|ui| {
        ui.radio_value(&mut s.horizontal, false, tr("vertical cut"));
        ui.radio_value(&mut s.horizontal, true, tr("horizontal cut"));
        ui.checkbox(&mut s.flip, tr("other side"));
    });
    let (place, line) = axes(s);
    ui.horizontal_wrapped(|ui| {
        let mut middle = s.at.is_none();
        ui.checkbox(&mut middle, tr("through the middle"));
        if middle {
            s.at = None;
        } else {
            let at = s.at.get_or_insert(0.0);
            ui.label(place);
            ui.add(egui::DragValue::new(at).speed(0.5).max_decimals(3));
        }
    });
    // a half section: cut on one side of a point of the line alone
    let mut half = s.half.is_some();
    ui.add_enabled_ui(s.step.is_none() && s.bend.is_none(), |ui| {
        ui.checkbox(&mut half, tr("half")).on_hover_text(tr(
            "one half of the view is cut, the other shows the model from outside, with its middle line between them",
        ));
    });
    if half != s.half.is_some() {
        s.half = half.then(Half::default);
    }
    if let (Some(h), None, None) = (s.half.as_mut(), s.step, s.bend) {
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("ends at"));
            let mut middle = h.at.is_none();
            ui.checkbox(&mut middle, tr("the middle"));
            if middle {
                h.at = None;
            } else {
                let at = h.at.get_or_insert(0.0);
                ui.label(line);
                ui.add(egui::DragValue::new(at).speed(0.5).max_decimals(3));
            }
            ui.checkbox(&mut h.past, tr("the other half"));
        });
    }
    // a stepped (offset) cut: the plane moves at a point along the line
    let mut stepped = s.step.is_some();
    ui.add_enabled_ui(s.half.is_none(), |ui| {
        ui.checkbox(&mut stepped, tr("stepped")).on_hover_text(tr(
            "the cutting plane steps across at a point along the line, to pass through features not in one plane",
        ));
    });
    if stepped != s.step.is_some() {
        s.step = stepped.then(|| [0.0, s.at.unwrap_or(0.0)]);
    }
    // an aligned cut: the line bends at a point, the arm past it turned back
    let mut bent = s.bend.is_some();
    ui.add_enabled_ui(s.step.is_none() && s.half.is_none(), |ui| {
        ui.checkbox(&mut bent, tr("aligned")).on_hover_text(tr(
            "the cutting line bends at a point (through a hub, say) and the arm past it is turned into the plane of the first",
        ));
    });
    if bent != s.bend.is_some() {
        s.bend = bent.then_some([0.0, 30.0]);
    }
    if let (Some(b), None) = (s.bend.as_mut(), s.step) {
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("bends at"));
            ui.label(line);
            ui.add(egui::DragValue::new(&mut b[0]).speed(0.5).max_decimals(3));
            ui.label(tr("by"));
            ui.add(
                egui::DragValue::new(&mut b[1])
                    .speed(0.5)
                    .range(-80.0..=80.0)
                    .suffix("°"),
            );
        });
    }
    if let Some(st) = s.step.as_mut() {
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("steps at"));
            ui.label(line);
            ui.add(egui::DragValue::new(&mut st[0]).speed(0.5).max_decimals(3));
            ui.label(tr("then at"));
            ui.label(place);
            ui.add(egui::DragValue::new(&mut st[1]).speed(0.5).max_decimals(3));
        });
    }
}

/// A share set as a percentage.
fn percent(ui: &mut egui::Ui, share: &mut f64, range: std::ops::RangeInclusive<f64>) {
    let mut pct = *share * 100.0;
    if ui
        .add(
            egui::DragValue::new(&mut pct)
                .speed(0.5)
                .range(range)
                .max_decimals(1),
        )
        .changed()
    {
        *share = pct / 100.0;
    }
}

fn detail_ui(ui: &mut egui::Ui, i: usize, d: &mut Detail, others: &[String], own: &str) {
    egui::Grid::new(("drawing_detail", i))
        .num_columns(2)
        .show(ui, |ui| {
            ui.label(tr("Of the view"));
            egui::ComboBox::from_id_salt(("detail-of", i))
                .selected_text(said(&d.of))
                .show_ui(ui, |ui| {
                    for name in others.iter().filter(|n| *n != own) {
                        ui.selectable_value(&mut d.of, name.clone(), said(name));
                    }
                });
            ui.end_row();
            ui.label(tr("Centre (%)"))
                .on_hover_text(tr("of the view's width and height"));
            ui.horizontal(|ui| {
                for c in &mut d.centre {
                    percent(ui, c, 0.0..=100.0);
                }
            });
            ui.end_row();
            ui.label(tr("Radius (%)")).on_hover_text(tr("of the view"));
            percent(ui, &mut d.radius, 2.0..=60.0);
            ui.end_row();
            ui.label(tr("Times larger"));
            egui::ComboBox::from_id_salt(("detail-factor", i))
                .selected_text(format!("{}×", d.factor))
                .show_ui(ui, |ui| {
                    for f in [2.0, 4.0, 5.0, 10.0] {
                        ui.selectable_value(&mut d.factor, f, format!("{f}×"));
                    }
                });
            ui.end_row();
        });
    if Side::of_name(&d.of).is_none() && !others.contains(&d.of) {
        let warn = ui.visuals().warn_fg_color;
        ui.colored_label(warn, tr("the view it is of is gone"));
    }
}

fn auxiliary_ui(ui: &mut egui::Ui, dir: &mut [f64; 3], up: &mut Option<[f64; 3]>, look: &Look) {
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Looking along"));
        for v in dir.iter_mut() {
            ui.add(
                egui::DragValue::new(v)
                    .speed(0.01)
                    .range(-1.0..=1.0)
                    .max_decimals(4),
            );
        }
    });
    ui.horizontal_wrapped(|ui| {
        if ui
            .add_enabled(
                look.face_dir.is_some(),
                egui::Button::new(tr("Square to the selected face")),
            )
            .on_disabled_hover_text(tr("View > Select faces, then click a planar face"))
            .clicked()
        {
            if let Some(f) = look.face_dir {
                (*dir, *up) = (f, None);
            }
        }
        if ui.button(tr("As the 3D view looks")).clicked() {
            (*dir, *up) = (look.camera.0, Some(look.camera.1));
        }
    });
}

fn broken_ui(ui: &mut egui::Ui, i: usize, b: &mut Broken) {
    ui.horizontal(|ui| side_ui(ui, ("broken-of", i), &mut b.of));
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Taken out from (% of length)"));
        percent(ui, &mut b.from, 0.0..=100.0);
        percent(ui, &mut b.to, 0.0..=100.0);
    });
}
