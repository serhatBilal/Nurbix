//! What stands round the sketch's canvas: its ribbon, the strip with the active tool's hint
//! and settings, and the side panel with the operation the sketch makes and its constraints.

use super::*;
use crate::keys::Keys;
use crate::ui::icons::{self, Icon};
use crate::ui::strip::{self, Btn, Group, Host};

/// What a button of the sketch's ribbon does.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Act {
    Tool(Tool),
    Constrain(&'static str),
    Fillet,
    Chamfer,
    Offset,
    CloseGaps,
    TangentCircle,
    Mirror,
    Pattern,
    Move,
    Project,
    Picture,
    Construction,
    Combs,
    Behind,
    Fit,
    Undo,
    Redo,
    Finish,
    Cancel,
}

/// The drawing tools: button, name, key, and what to click.
const TOOLS: &[(Tool, Icon, &str, Option<egui::Key>, &str)] = &[
    (
        Tool::Select,
        Icon::Cursor,
        "Select",
        None,
        "click to pick (Shift adds), drag a point to move it, drag over empty space to pick what is inside",
    ),
    (
        Tool::Line,
        Icon::SkLine,
        "Line",
        Some(egui::Key::L),
        "click the ends one after another; near level or upright the line snaps and stays so; Esc ends",
    ),
    (
        Tool::Rect,
        Icon::SkRect,
        "Rectangle",
        Some(egui::Key::R),
        "click two opposite corners",
    ),
    (
        Tool::Circle,
        Icon::SkCircle,
        "Circle",
        Some(egui::Key::C),
        "click the centre, then a point of the circle",
    ),
    (
        Tool::Arc,
        Icon::SkArc,
        "Arc",
        Some(egui::Key::A),
        "click the centre, the start, then the end (counter-clockwise)",
    ),
    (
        Tool::Slot,
        Icon::SkSlot,
        "Slot",
        None,
        "click the two centres, then the half width",
    ),
    (
        Tool::Polygon,
        Icon::SkPolygon,
        "Polygon",
        None,
        "click the centre, then a corner",
    ),
    (
        Tool::Spline,
        Icon::SkSpline,
        "Spline",
        Some(egui::Key::S),
        "click the points it passes through; Enter or a right click ends it",
    ),
    (
        Tool::Ellipse,
        Icon::SkEllipse,
        "Ellipse",
        None,
        "click the centre, the end of the long axis, then the width",
    ),
    (
        Tool::Arc3,
        Icon::SkArc3,
        "Arc 3-pt",
        None,
        "click the two ends, then a point of the arc",
    ),
    (
        Tool::Circle3,
        Icon::SkCircle3,
        "Circle 3-pt",
        None,
        "click three points of the circle",
    ),
    (
        Tool::TangentArc,
        Icon::SkTangentArc,
        "Tangent arc",
        None,
        "click the end of a line, then the arc's end",
    ),
    (
        Tool::Text,
        Icon::SkText,
        "Text",
        None,
        "the text: click where its baseline starts",
    ),
    (
        Tool::Trim,
        Icon::SkTrim,
        "Trim",
        Some(egui::Key::T),
        "click the piece to take away, up to the next crossings",
    ),
    (
        Tool::Extend,
        Icon::SkExtend,
        "Extend",
        None,
        "click a line near the end to carry on to the next curve",
    ),
    (
        Tool::Split,
        Icon::SkBreak,
        "Split",
        None,
        "click a line or an arc where it is to be cut in two",
    ),
];

/// The constraints: what they are applied by, icon, name, key, and what to select first.
const CONSTRAINTS: &[(&str, Icon, &str, Option<egui::Key>, &str)] = &[
    (
        "horizontal",
        Icon::SkHorizontal,
        "Horizontal",
        Some(egui::Key::H),
        "a line, or two points",
    ),
    (
        "vertical",
        Icon::SkVertical,
        "Vertical",
        Some(egui::Key::V),
        "a line, or two points",
    ),
    (
        "coincident",
        Icon::SkCoincident,
        "Coincident",
        None,
        "two points",
    ),
    (
        "on-line",
        Icon::SkOnLine,
        "Point on line",
        None,
        "a point and a line",
    ),
    (
        "midpoint",
        Icon::SkMidpoint,
        "Midpoint",
        None,
        "a point and a line",
    ),
    ("parallel", Icon::SkParallel, "Parallel", None, "two lines"),
    (
        "perpendicular",
        Icon::SkPerpendicular,
        "Perpendicular",
        None,
        "two lines",
    ),
    (
        "collinear",
        Icon::SkCollinear,
        "Collinear",
        None,
        "two lines",
    ),
    (
        "equal",
        Icon::SkEqual,
        "Equal",
        Some(egui::Key::E),
        "two lines, or two circles",
    ),
    (
        "tangent",
        Icon::SkTangent,
        "Tangent",
        None,
        "a line and a circle or an arc, two circles, or a spline and the line or arc it meets",
    ),
    (
        "concentric",
        Icon::SkConcentric,
        "Concentric",
        None,
        "two circles",
    ),
    ("fixed", Icon::SkFixed, "Fix", None, "a point"),
    (
        "g2",
        Icon::SkSmooth,
        "Smooth (G2)",
        None,
        "a spline and the line or arc at one of its ends",
    ),
    ("free-end", Icon::SkFreeEnd, "Free end", None, "a spline"),
];

/// What keys can run in the sketcher: the act, its name, the key it comes with.
fn key_acts() -> impl Iterator<Item = (Act, &'static str, Option<egui::Key>)> {
    use egui::Key;
    let tools = TOOLS.iter().map(|x| (Act::Tool(x.0), x.2, x.3));
    let constraints = CONSTRAINTS.iter().map(|x| (Act::Constrain(x.0), x.2, x.3));
    tools.chain(constraints).chain([
        (Act::Constrain("dimension"), "Dimension", Some(Key::D)),
        (Act::Constrain("arc-length"), "Arc length", None),
        (Act::Construction, "Construction", Some(Key::X)),
        (Act::TangentCircle, "Tangent circle", None),
        (Act::Mirror, "Mirror", None),
        (Act::Project, "Use model edges", None),
        (Act::Combs, "Combs", None),
        (Act::Behind, "Model", None),
        (Act::Picture, "Picture", None),
        (Act::Fit, "Fit", Some(Key::F)),
        (Act::Finish, "Finish", None),
    ])
}

/// The name a sketch tool's keys are kept under.
fn key_id(name: &str) -> String {
    format!("sketch.{name}")
}

/// The sketcher's tools for the list of shortcuts: name kept under, name, the keys it comes with.
pub fn shortcuts() -> Vec<(String, &'static str, Option<Keys>)> {
    key_acts()
        .map(|(_, name, k)| (key_id(name), name, k.map(Keys::plain)))
        .collect()
}

/// Whether the ribbon has a button of that name.
#[cfg(test)]
pub fn has_button(name: &str) -> bool {
    let tool = TOOLS.iter().any(|t| t.2 == name);
    tool || CONSTRAINTS.iter().any(|c| c.2 == name)
        || ["Finish", "Cancel", "Dimension"].contains(&name)
}

impl Host<Act> for SketchSession {
    fn wanted(&self, _act: Act, name: &str) -> bool {
        self.shown_button == Some(name)
    }

    fn tip(&self, act: Act, resp: egui::Response) -> egui::Response {
        let (name, key, what, select) = match act {
            Act::Tool(t) => {
                let Some(x) = TOOLS.iter().find(|x| x.0 == t) else {
                    return resp;
                };
                (x.2, x.3, x.4, false)
            }
            Act::Constrain("dimension") => (
                "Dimension",
                Some(egui::Key::D),
                "a line, a circle, an arc, two points, a point and a line, or two lines (their angle)",
                true,
            ),
            Act::Constrain("arc-length") => ("Arc length", None, "an arc", true),
            Act::Constrain(k) => {
                let Some(x) = CONSTRAINTS.iter().find(|x| x.0 == k) else {
                    return resp;
                };
                (x.2, x.3, x.4, true)
            }
            Act::TangentCircle => (
                "Tangent circle",
                None,
                "a circle tangent to the three lines or circles selected (the solver places it)",
                false,
            ),
            Act::Mirror => (
                "Mirror",
                None,
                "mirror the selected lines, arcs and circles across the last line selected (kept symmetric to it)",
                false,
            ),
            Act::Project => (
                "Use model edges",
                None,
                "bring the picked face's outline and the picked edges into the sketch, projected onto its plane",
                false,
            ),
            Act::Construction => (
                "Construction",
                Some(egui::Key::X),
                "make the selected lines, circles and arcs construction geometry (or normal again): kept for reference and constraints, left out of profiles and paths",
                false,
            ),
            Act::Behind => (
                "Model",
                None,
                "the model's edges behind the sketch; those in its plane catch what is drawn near them",
                false,
            ),
            Act::Combs => (
                "Combs",
                None,
                "the splines' curvature combs: how their bending changes along them",
                false,
            ),
            Act::Move => (
                "Move",
                None,
                "move, turn and scale what is selected, a drawing brought in, say",
                false,
            ),
            Act::Picture => (
                "Picture",
                None,
                "a photo, a scan or a catalogue page under the sketch, to draw over (a picture file can also be dropped here)",
                false,
            ),
            _ => return resp,
        };
        resp.on_hover_ui(|ui| {
            ui.set_max_width(320.0);
            ui.horizontal(|ui| {
                ui.strong(tr(name));
                if let Some(k) = crate::keys::of(&key_id(name), key.map(Keys::plain)) {
                    ui.weak(k.shown());
                }
            });
            if select {
                ui.label(tf!("select {}", tr(what)));
            } else {
                ui.label(tr(what));
            }
        })
    }

    fn popup(&mut self, ui: &mut egui::Ui, act: Act) {
        // (fields and buttons, not the entries of a menu)
        ui.reset_style();
        ui.set_min_width(220.0);
        ui.with_layout(egui::Layout::top_down(egui::Align::Min), |ui| {
            self.settings_of(ui, act)
        });
    }
}

impl SketchSession {
    /// What a button with a window of its own asks for.
    fn settings_of(&mut self, ui: &mut egui::Ui, act: Act) {
        match act {
            Act::Fillet | Act::Chamfer => {
                let chamfer = act == Act::Chamfer;
                ui.weak(tr("select a corner point first"));
                ui.horizontal(|ui| {
                    ui.label(tr(if chamfer { "Size" } else { "Radius" }));
                    ui.add(
                        crate::units::len(&mut self.corner)
                            .speed(0.1)
                            .range(1e-6..=1e9),
                    );
                    if ui.button(tr("Apply")).clicked() {
                        self.round_selected(chamfer);
                        ui.close();
                    }
                });
            }
            Act::Offset => {
                ui.set_max_width(300.0);
                ui.weak(tr(
                    "copies of the selected lines, arcs and circles d away: closed chains and circles outwards (inwards when d is negative), open chains to their left",
                ));
                ui.horizontal(|ui| {
                    ui.label(tr("Distance"));
                    ui.add(crate::units::len(&mut self.offset).speed(0.05));
                    if ui.button(tr("Apply")).clicked() {
                        self.offset_selection();
                        ui.close();
                    }
                });
            }
            Act::CloseGaps => {
                ui.set_max_width(300.0);
                ui.weak(tr(
                    "join open ends of lines, arcs and splines no further apart than the gap (an imported drawing whose outlines do not quite meet)",
                ));
                ui.horizontal(|ui| {
                    ui.label(tr("Gap"));
                    ui.add(
                        crate::units::len(&mut self.gap)
                            .speed(0.005)
                            .range(0.0..=100.0),
                    );
                    if ui.button(tr("Apply")).clicked() {
                        self.snap();
                        let (joined, open) = crate::sketch::close_gaps(&mut self.data.sk, self.gap);
                        self.solve();
                        self.status = tf!("Close gaps: {} joined, {} ends left open", joined, open);
                        ui.close();
                    }
                });
            }
            Act::Pattern => self.pattern_popup(ui),
            Act::Move => self.move_popup(ui),
            _ => {}
        }
    }
}

/// The choice of where an extrusion ends: at its depth, to both sides, through the body (for a
/// cut), at a flat face level with the sketch (`levels`, asked for when the list is opened) or
/// at the face picked on the view. Whether it was changed.
pub fn end_combo(
    ui: &mut egui::Ui,
    id: impl std::hash::Hash + std::fmt::Debug,
    end: &mut crate::seat::End,
    cut: bool,
    on_body: bool,
    picked: Option<crate::model::FaceRef>,
    levels: impl FnOnce() -> Vec<(f64, crate::model::FaceRef)>,
) -> bool {
    use crate::seat::End;
    let was = *end;
    let now = match end {
        End::Blind => "at a depth",
        End::Symmetric => "to both sides",
        End::Through => "through all",
        End::UpTo(_) => "at a face",
    };
    egui::ComboBox::from_id_salt(id)
        .selected_text(tr(now))
        .show_ui(ui, |ui| {
            ui.selectable_value(end, End::Blind, tr("at a depth"));
            ui.selectable_value(end, End::Symmetric, tr("to both sides"));
            if !on_body {
                return;
            }
            if cut || was == End::Through {
                ui.selectable_value(end, End::Through, tr("through all"));
            }
            if let Some(face) = picked {
                ui.selectable_value(end, End::UpTo(face), tr("at the face picked"));
            }
            for (d, face) in levels() {
                let far = crate::units::length(d);
                ui.selectable_value(end, End::UpTo(face), tf!("at the face {} away", far));
            }
        });
    *end != was
}

impl SketchSession {
    fn pattern_popup(&mut self, ui: &mut egui::Ui) {
        crate::ui::rows(ui, "sketch-pattern", |ui| {
            ui.label(tr("Instances"));
            ui.add(egui::DragValue::new(&mut self.pat_count).range(2..=500));
            ui.end_row();
            ui.label(tr("Step"));
            ui.horizontal(|ui| {
                for (v, p) in self.pat_step.iter_mut().zip(["X ", "Y "]) {
                    ui.add(crate::units::len(v).speed(0.1).prefix(p));
                }
            });
            ui.end_row();
            ui.label("");
            if ui.button(tr("Linear")).clicked() {
                self.pattern_selection(false);
                ui.close();
            }
            ui.end_row();
            ui.label(tr("Angle"));
            ui.add(
                egui::DragValue::new(&mut self.pat_angle)
                    .speed(1.0)
                    .range(-360.0..=360.0)
                    .suffix("°"),
            );
            ui.end_row();
            ui.label("");
            if ui
                .button(tr("Circular"))
                .on_hover_text(tr("about the last point selected, else the origin"))
                .clicked()
            {
                self.pattern_selection(true);
                ui.close();
            }
            ui.end_row();
        });
    }

    /// The selected corner rounded (or cut off, with `chamfer`) by the size set.
    fn round_selected(&mut self, chamfer: bool) {
        let [p] = self.selected_points()[..] else {
            self.status = tr("Select one corner point first").into();
            return;
        };
        let before = self.data.sk.clone();
        match crate::sketch::round_corner(&mut self.data.sk, p, self.corner, chamfer) {
            Ok(()) => {
                self.undo.push((before, self.data.picture.clone()));
                self.redo.clear();
                self.sel.clear();
                self.solve();
            }
            Err(e) => {
                self.data.sk = before;
                self.status = crate::i18n::tr_said(&e);
            }
        }
    }

    pub(super) fn choose_tool(&mut self, t: Tool) {
        self.finish_spline();
        self.tool = t;
        self.pending = Pending::None;
    }

    /// The sketch's own ribbon.
    pub fn ribbon(&mut self, ui: &mut egui::Ui) {
        let b = |act: Act, icon: Icon, name: &'static str| Btn {
            act,
            icon,
            name,
            on: false,
            enabled: true,
            menu: false,
        };
        let tool = |t: Tool| {
            let x = TOOLS.iter().find(|x| x.0 == t).unwrap_or(&TOOLS[0]);
            Btn {
                on: self.tool == t,
                ..b(Act::Tool(t), x.1, x.2)
            }
        };
        let menu = |act: Act, icon: Icon, name: &'static str| Btn {
            menu: true,
            ..b(act, icon, name)
        };
        let group = |name: &'static str, items: Vec<Btn<Act>>| Group {
            name,
            items,
            compact: false,
        };
        let any = !self.sel.is_empty();
        let mut groups = vec![
            group(
                "Sketch",
                vec![
                    b(Act::Finish, Icon::Check, "Finish"),
                    b(Act::Cancel, Icon::Cross, "Cancel"),
                ],
            ),
            group(
                "Draw",
                [
                    Tool::Select,
                    Tool::Line,
                    Tool::Rect,
                    Tool::Circle,
                    Tool::Arc,
                    Tool::Slot,
                    Tool::Polygon,
                ]
                .map(tool)
                .to_vec(),
            ),
            Group {
                name: "Curves",
                compact: true,
                items: [
                    Tool::Spline,
                    Tool::Ellipse,
                    Tool::Arc3,
                    Tool::Circle3,
                    Tool::TangentArc,
                    Tool::Text,
                ]
                .map(tool)
                .to_vec(),
            },
            group(
                "Dimension",
                vec![Btn {
                    enabled: any,
                    ..b(Act::Constrain("dimension"), Icon::SkDimension, "Dimension")
                }],
            ),
            Group {
                name: "Constrain",
                compact: true,
                items: CONSTRAINTS
                    .iter()
                    .map(|x| Btn {
                        enabled: any,
                        ..b(Act::Constrain(x.0), x.1, x.2)
                    })
                    .chain([Btn {
                        enabled: any,
                        ..b(
                            Act::Constrain("arc-length"),
                            Icon::SkArcLength,
                            "Arc length",
                        )
                    }])
                    .chain([Btn {
                        enabled: any,
                        ..b(Act::Construction, Icon::SkConstruction, "Construction")
                    }])
                    .collect(),
            },
            group(
                "Edit",
                vec![
                    tool(Tool::Trim),
                    menu(Act::Fillet, Icon::Fillet, "Fillet"),
                    menu(Act::Chamfer, Icon::Chamfer, "Chamfer"),
                    menu(Act::Offset, Icon::SkOffset, "Offset"),
                    menu(Act::Pattern, Icon::Pattern, "Pattern"),
                    menu(Act::Move, Icon::Move, "Move"),
                    Btn {
                        enabled: any,
                        ..b(Act::Mirror, Icon::Mirror, "Mirror")
                    },
                ],
            ),
            group(
                "More",
                vec![
                    tool(Tool::Extend),
                    tool(Tool::Split),
                    menu(Act::CloseGaps, Icon::SkCloseGaps, "Close gaps"),
                    Btn {
                        enabled: any,
                        ..b(Act::TangentCircle, Icon::SkTangentCircle, "Tangent circle")
                    },
                    Btn {
                        enabled: !self.reference.is_empty(),
                        ..b(Act::Project, Icon::SkProject, "Use model edges")
                    },
                    Btn {
                        on: self.combs,
                        ..b(Act::Combs, Icon::SkCombs, "Combs")
                    },
                    Btn {
                        on: self.data.picture.as_ref().is_some_and(|p| p.shown),
                        ..b(Act::Picture, Icon::SkPicture, "Picture")
                    },
                ],
            ),
            group(
                "View",
                vec![
                    Btn {
                        enabled: !self.undo.is_empty(),
                        ..b(Act::Undo, Icon::Undo, "Undo")
                    },
                    Btn {
                        enabled: !self.redo.is_empty(),
                        ..b(Act::Redo, Icon::Redo, "Redo")
                    },
                    b(Act::Fit, Icon::Fit, "Fit"),
                    Btn {
                        on: self.behind_shown,
                        ..b(Act::Behind, Icon::EdgePick, "Model")
                    },
                ],
            ),
        ];
        // (the finish stands out: lit in the accent colour)
        groups[0].items[0].on = true;
        if let Some(a) = strip::show(ui, "sketch", &groups, self) {
            self.act(a);
        }
    }

    fn act(&mut self, a: Act) {
        match a {
            Act::Tool(t) => self.choose_tool(t),
            Act::Constrain(k) => self.apply(k),
            Act::TangentCircle => self.tangent_circle(),
            Act::Mirror => self.mirror_selection(),
            Act::Project => self.use_reference(),
            Act::Construction => self.toggle_construction(),
            Act::Combs => self.combs = !self.combs,
            Act::Behind => self.behind_shown = !self.behind_shown,
            Act::Picture => self.picture_button(),
            Act::Fit => self.fit(),
            Act::Undo => self.undo_step(),
            Act::Redo => self.redo_step(),
            Act::Finish => self.asked = Outcome::Finish,
            Act::Cancel => self.asked = Outcome::Cancel,
            Act::Fillet
            | Act::Chamfer
            | Act::Offset
            | Act::CloseGaps
            | Act::Pattern
            | Act::Move => {}
        }
    }

    /// The keys of the tools and constraints (while no field is typed in).
    pub(super) fn shortcuts(&mut self, ui: &egui::Ui) {
        if ui.ctx().egui_wants_keyboard_input() || crate::keys::waiting() {
            return;
        }
        let acts: Vec<(Act, Keys)> = key_acts()
            .filter_map(|(a, name, k)| {
                Some((a, crate::keys::of(&key_id(name), k.map(Keys::plain))?))
            })
            .collect();
        for (k, held) in crate::keys::pressed(ui.ctx()) {
            if let Some(a) = crate::keys::find(k, acts.iter().copied()).filter(|_| !held) {
                self.act(a);
            }
        }
    }

    /// The strip over the canvas: the active tool, what to click, its settings.
    pub(super) fn tool_strip(&mut self, ui: &mut egui::Ui) {
        let pal = crate::ui::palette(ui.ctx());
        let x = TOOLS.iter().find(|x| x.0 == self.tool).unwrap_or(&TOOLS[0]);
        let bar = egui::Frame::new()
            .fill(pal.panel)
            .inner_margin(egui::Margin::symmetric(8, 2));
        bar.show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.set_min_width(ui.available_width());
                ui.set_min_height(28.0);
                let (r, _) = ui.allocate_exact_size(Vec2::splat(18.0), Sense::hover());
                icons::paint(ui.painter(), r, x.1, pal.text);
                ui.strong(tr(x.2));
                match self.tool {
                    Tool::Polygon => {
                        ui.label(tr("Sides"));
                        ui.add(egui::DragValue::new(&mut self.sides).range(3..=64));
                    }
                    Tool::Text => {
                        ui.add(egui::TextEdit::singleline(&mut self.text).desired_width(160.0));
                        ui.label(tr("Height"));
                        ui.add(
                            crate::units::len(&mut self.text_height)
                                .speed(0.1)
                                .range(1e-3..=1e6),
                        );
                        let fonts = crate::text::fonts();
                        self.text_font = self.text_font.min(fonts.len().saturating_sub(1));
                        egui::ComboBox::from_id_salt("sketch-font")
                            .width(150.0)
                            .selected_text(
                                fonts.get(self.text_font).map_or("", |f| f.name.as_str()),
                            )
                            .show_ui(ui, |ui| {
                                for (i, f) in fonts.iter().enumerate() {
                                    ui.selectable_value(&mut self.text_font, i, &f.name);
                                }
                            });
                    }
                    _ => {}
                }
                ui.add(
                    egui::Label::new(egui::RichText::new(tr(x.4)).color(pal.text_dim)).truncate(),
                );
            })
        });
    }

    /// The side panel: what the sketch makes, then the sketch itself and its constraints.
    pub fn side_panel(&mut self, ui: &mut egui::Ui) {
        let out = egui::ScrollArea::vertical()
            .id_salt("sketch-panel")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                ui.set_max_width(ui.available_width() - 6.0);
                if crate::ui::section(ui, tr("Operation")) {
                    self.operation_ui(ui);
                }
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    let finish = egui::Button::new(
                        egui::RichText::new(tr("Finish sketch")).color(Color32::WHITE),
                    )
                    .fill(crate::ui::palette(ui.ctx()).accent);
                    if ui.add(finish).clicked() {
                        self.asked = Outcome::Finish;
                    }
                    if ui.button(tr("Cancel")).clicked() {
                        self.asked = Outcome::Cancel;
                    }
                });
                if crate::ui::section(ui, tr("Sketch")) {
                    self.about_ui(ui);
                }
                if crate::ui::section(ui, tr("Picture under it")) {
                    self.picture_ui(ui);
                }
                if crate::ui::section(ui, tr("Constraints")) {
                    self.constraints_ui(ui);
                }
            });
        crate::ui::dock::report_overflow(tr("Sketch"), out.content_size.x - out.inner_rect.width());
    }

    /// The plane, and what is drawn on it.
    fn about_ui(&mut self, ui: &mut egui::Ui) {
        crate::ui::rows(ui, "sketch-about", |ui| {
            ui.label(tr("Plane"));
            egui::ComboBox::from_id_salt("sketch-plane")
                .selected_text(tr(self.data.plane.label()))
                .show_ui(ui, |ui| {
                    for p in crate::sketch::SketchPlane::ALL {
                        let r = ui.selectable_value(&mut self.data.plane, p, tr(p.label()));
                        if r.changed() {
                            // (no longer on the face it was started on)
                            self.data.on = None;
                            self.data.base = None;
                            self.on_round = false;
                            if matches!(self.op, SketchOp::Wrap { .. }) {
                                self.op = SketchOp::Extrude { depth: 5.0 };
                            }
                        }
                    }
                });
            ui.end_row();
            let (profiles, open) = crate::sketch::profiles(&self.data.sk);
            ui.label(tr("Closed regions"));
            ui.label(profiles.len().to_string());
            ui.end_row();
            if open > 0 {
                ui.label(tr("Open chains"));
                ui.label(open.to_string());
                ui.end_row();
            }
        });
        let sk = &self.data.sk;
        ui.weak(tf!(
            "{} points · {} lines · {} circles · {} arcs",
            sk.num_points(),
            sk.num_lines(),
            sk.num_circles(),
            sk.num_arcs()
        ));
    }

    /// What the sketch becomes when finished, and its numbers.
    fn operation_ui(&mut self, ui: &mut egui::Ui) {
        const NAMES: [&str; 14] = [
            "Extrude",
            "Revolve",
            "Loft (taper/twist)",
            "Shell (open box)",
            "Pipe (along path)",
            "Extrude with draft",
            "Sweep (loops along path)",
            "Helix (coil / spring)",
            "Rib (open line, wall to wall)",
            "Weldment (members along lines)",
            "Roof (sloped faces over the loops)",
            "Flat face (a section for a loft)",
            "Curves (guides, paths, borders)",
            "Wrap round the curved face",
        ];
        let kind = |op: &SketchOp| match op {
            SketchOp::Extrude { .. } => 0,
            SketchOp::Revolve { .. } => 1,
            SketchOp::Loft { .. } => 2,
            SketchOp::Shell { .. } => 3,
            SketchOp::Pipe { .. } => 4,
            SketchOp::Draft { .. } => 5,
            SketchOp::Sweep { .. } => 6,
            SketchOp::Helix { .. } => 7,
            SketchOp::Rib { .. } => 8,
            SketchOp::Weldment { .. } => 9,
            SketchOp::Roof { .. } => 10,
            SketchOp::Flat => 11,
            SketchOp::Curves => 12,
            SketchOp::Wrap { .. } => 13,
        };
        let mut which = kind(&self.op);
        crate::ui::rows(ui, "sketch-op", |ui| {
            // (faces are parted along the lines themselves)
            if self.join == Join::Split && (self.target.is_some() || self.tool_index.is_some()) {
                if self.target.is_some() {
                    self.join_row(ui);
                }
                self.reach_rows(ui);
                return;
            }
            ui.label(tr("Makes"));
            egui::ComboBox::from_id_salt("sketch-op-kind")
                .width(170.0)
                .selected_text(tr(NAMES[which]))
                .truncate()
                .show_ui(ui, |ui| {
                    // (a tool of a body is a solid)
                    let tool = self.tool_index.is_some();
                    // (and only what joins a body lies round its face)
                    let wrap = self.on_round && (tool || self.join != Join::New);
                    // (members are put on curves by a command of their own now)
                    let old = matches!(self.op, SketchOp::Weldment { .. });
                    let shown = |i: usize| match i {
                        9 => old,
                        13 => wrap,
                        11 | 12 => !tool,
                        _ => true,
                    };
                    for (i, n) in NAMES.iter().enumerate().filter(|(i, _)| shown(*i)) {
                        ui.selectable_value(&mut which, i, tr(n));
                    }
                });
            ui.end_row();
            if self.target.is_some() && !matches!(self.op, SketchOp::Flat | SketchOp::Curves) {
                self.join_row(ui);
            }
            if which != kind(&self.op) {
                self.op = self.op_of(which);
            }
            self.op_rows(ui);
        });
        if matches!(self.op, SketchOp::Sweep { .. }) {
            self.sweep_ui(ui);
        }
    }

    /// How the solid joins the body it is sketched on.
    fn join_row(&mut self, ui: &mut egui::Ui) {
        let before = self.join;
        ui.label(tr("Result"));
        ui.horizontal(|ui| {
            for (j, name) in [
                (Join::Cut, "Cut"),
                (Join::Boss, "Boss"),
                (Join::New, "New body"),
                (Join::Split, "Split faces"),
            ] {
                ui.selectable_value(&mut self.join, j, tr(name));
            }
        });
        ui.end_row();
        if before != self.join {
            // (faces are parted by the lines themselves, a solid is made of what they enclose)
            match (before, self.join) {
                (_, Join::Split) => {
                    self.op = self.op_of(if self.on_round { 13 } else { 12 });
                    self.data.end = crate::seat::End::Blind;
                }
                (_, Join::New) if self.wraps() => self.op = self.op_of(0),
                (Join::Split, _) if !self.wraps() => self.op = self.op_of(0),
                _ => {}
            }
            let cut = self.join == Join::Cut;
            if let SketchOp::Extrude { depth }
            | SketchOp::Loft { depth, .. }
            | SketchOp::Draft { depth, .. }
            | SketchOp::Shell { depth, .. } = &mut self.op
            {
                *depth = if cut { -depth.abs() } else { depth.abs() };
            }
        }
    }

    /// How far the lines that part the body's faces reach: the faces they are drawn on, or
    /// all those under them, through the body or to a depth.
    fn reach_rows(&mut self, ui: &mut egui::Ui) {
        use crate::seat::End;
        let now = match (self.op, self.data.end) {
            (SketchOp::Curves | SketchOp::Wrap { .. }, _) => 0,
            (_, End::Through) => 1,
            _ => 2,
        };
        const NAMES: [&str; 3] = [
            "only the face it is drawn on",
            "every face through the body",
            "the faces down to a depth",
        ];
        let mut which = now;
        ui.label(tr("Splits"));
        egui::ComboBox::from_id_salt("sketch-split-reach")
            .width(170.0)
            .selected_text(tr(NAMES[which]))
            .truncate()
            .show_ui(ui, |ui| {
                for (i, n) in NAMES.iter().enumerate() {
                    ui.selectable_value(&mut which, i, tr(n));
                }
            });
        ui.end_row();
        if which != now {
            let SketchOp::Extrude { depth } = self.op_of(0) else {
                return;
            };
            (self.op, self.data.end) = match which {
                0 if self.on_round => (self.op_of(13), End::Blind),
                0 => (SketchOp::Curves, End::Blind),
                1 => (SketchOp::Extrude { depth }, End::Through),
                _ => {
                    let depth = -depth.abs();
                    (SketchOp::Extrude { depth }, End::Blind)
                }
            };
        }
        if let (2, SketchOp::Extrude { depth }) = (which, &mut self.op) {
            ui.label(tr("Depth"));
            ui.add(crate::units::len(depth).speed(0.1).range(-1e6..=1e6));
            ui.end_row();
        }
    }

    /// The operation numbered `which`, keeping the depth there was.
    fn op_of(&self, which: usize) -> SketchOp {
        let depth = match self.op {
            SketchOp::Extrude { depth }
            | SketchOp::Loft { depth, .. }
            | SketchOp::Draft { depth, .. }
            | SketchOp::Shell { depth, .. }
            | SketchOp::Wrap { depth } => depth,
            _ => 5.0,
        };
        match which {
            0 => SketchOp::Extrude { depth },
            1 => SketchOp::Revolve {
                axis: ProfileAxis::Y,
                angle: 360.0,
            },
            2 => SketchOp::Loft {
                depth,
                scale: 0.5,
                twist: 0.0,
            },
            3 => SketchOp::Shell {
                depth,
                wall: 1.0,
                floor: 1.0,
            },
            4 => SketchOp::Pipe {
                radius: 2.0,
                wall: 0.0,
            },
            6 => SketchOp::Sweep {
                twist: 0.0,
                scale: 1.0,
                rise: 0.0,
            },
            7 => SketchOp::Helix {
                pitch: 5.0,
                turns: 5.0,
            },
            8 => SketchOp::Rib { thickness: 2.0 },
            9 => SketchOp::Weldment { section: 0 },
            10 => SketchOp::Roof { angle: 45.0 },
            11 => SketchOp::Flat,
            12 => SketchOp::Curves,
            13 => SketchOp::Wrap { depth: depth.abs() },
            _ => SketchOp::Draft { depth, angle: 5.0 },
        }
    }

    /// The operation's numbers, a row each.
    fn op_rows(&mut self, ui: &mut egui::Ui) {
        fn len(ui: &mut egui::Ui, name: &str, v: &mut f64, lo: f64) -> egui::Response {
            ui.label(tr(name));
            let r = ui.add(crate::units::len(v).speed(0.1).range(lo..=1e6));
            ui.end_row();
            r
        }
        fn num(
            ui: &mut egui::Ui,
            name: &str,
            v: &mut f64,
            (speed, lo, hi): (f64, f64, f64),
            unit: &str,
        ) {
            ui.label(tr(name));
            ui.add(
                egui::DragValue::new(v)
                    .speed(speed)
                    .range(lo..=hi)
                    .suffix(unit),
            );
            ui.end_row();
        }
        match &mut self.op {
            SketchOp::Extrude { depth } => {
                use crate::seat::End;
                let on_body =
                    self.tool_index.is_some() || (self.target.is_some() && self.join != Join::New);
                let cut = self.join == Join::Cut;
                ui.label(tr("Ends"));
                end_combo(
                    ui,
                    "sketch-end",
                    &mut self.data.end,
                    cut,
                    on_body,
                    None,
                    || self.levels.clone(),
                );
                ui.end_row();
                if matches!(self.data.end, End::Blind | End::Symmetric) {
                    len(ui, "Depth", depth, -1e6);
                }
            }
            SketchOp::Rib { thickness } => {
                len(ui, "Thickness", thickness, 1e-3).on_hover_text(tr(
                    "the rib fills from the open line to the selected body's walls, this thick about the sketch plane",
                ));
            }
            SketchOp::Sweep { twist, scale, rise } => {
                len(ui, "Rise", rise, -1e6)
                    .on_hover_text(tr("Rise (climb along the plane normal)"));
                num(ui, "Twist", twist, (0.5, -1e6, 1e6), "°");
                num(ui, "End scale", scale, (0.01, 0.05, 20.0), "");
            }
            SketchOp::Helix { pitch, turns } => {
                len(ui, "Pitch", pitch, 0.01);
                num(ui, "Turns", turns, (0.05, 0.05, 500.0), "");
                ui.label("");
                ui.weak(tr("(axis = sketch Y, x = radius)"));
                ui.end_row();
            }
            SketchOp::Flat | SketchOp::Curves => {}
            SketchOp::Wrap { depth } => {
                len(ui, "Depth", depth, 1e-3).on_hover_text(tr(
                    "how far it is raised from the face or sunk into it, square to the face everywhere",
                ));
            }
            SketchOp::Roof { angle } => num(ui, "Slope", angle, (0.5, 1.0, 89.0), "°"),
            SketchOp::Draft { depth, angle } => {
                len(ui, "Depth", depth, -1e6);
                num(ui, "Draft", angle, (0.2, -60.0, 60.0), "°");
            }
            SketchOp::Pipe { radius, wall } => {
                len(ui, "Radius", radius, 0.01);
                len(ui, "Wall (0 = solid)", wall, 0.0);
            }
            SketchOp::Weldment { section } => {
                ui.label(tr("Section"));
                section_combo(ui, "sketch-section", section);
                ui.end_row();
            }
            SketchOp::Shell { depth, wall, floor } => {
                len(ui, "Depth", depth, -1e6);
                len(ui, "Wall", wall, 0.01);
                len(ui, "Floor", floor, 0.0);
            }
            SketchOp::Loft {
                depth,
                scale,
                twist,
            } => {
                len(ui, "Depth", depth, -1e6);
                num(ui, "End scale", scale, (0.01, 0.01, 20.0), "");
                num(ui, "Twist", twist, (1.0, -1e6, 1e6), "°");
            }
            SketchOp::Revolve { axis, angle } => {
                ui.label(tr("Axis"));
                ui.horizontal(|ui| {
                    ui.selectable_value(axis, ProfileAxis::X, "X");
                    ui.selectable_value(axis, ProfileAxis::Y, "Y");
                });
                ui.end_row();
                num(ui, "Angle", angle, (1.0, 1.0, 360.0), "°");
            }
        }
    }

    /// A sweep's path: the open chain sketched, model edges, or points in space.
    fn sweep_ui(&mut self, ui: &mut egui::Ui) {
        ui.weak(tr("Closed loops sweep along the open path"));
        ui.separator();
        ui.label(tr(
            "Path along model edges (replaces the points and the chain)",
        ))
        .on_hover_text(tr(
            "profile around the path start (marked); sharp corners mitred",
        ));
        let hints = self.edge_hints.clone();
        let mut chosen = None;
        for (path, name, what) in [
            (
                &hints.tangent,
                "Path from selected edge",
                "the picked edge and the edges that continue it without a kink",
            ),
            (
                &hints.outline,
                "Outline from edge",
                "also turns at sharp corners where one edge continues",
            ),
        ] {
            if ui
                .add_enabled(path.is_some(), egui::Button::new(tr(name)))
                .on_hover_text(tr(what))
                .on_disabled_hover_text(tr("pick an edge in the 3D view first (Select edges)"))
                .clicked()
            {
                chosen = path.clone();
            }
        }
        let why = match &hints.picked {
            Some(Err(why)) => crate::i18n::tr_said(why),
            _ => tr(
                "Ctrl+click two or more edges that join end to end in the 3D view (Select edges)",
            )
            .to_string(),
        };
        if ui
            .add_enabled(
                matches!(hints.picked, Some(Ok(_))),
                egui::Button::new(tf!("Path from picked edges ({})", hints.count)),
            )
            .on_hover_text(tr("the picked edges in the order they join"))
            .on_disabled_hover_text(why)
            .clicked()
        {
            if let Some(Ok(path)) = &hints.picked {
                chosen = Some(path.clone());
            }
        }
        if let Some(path) = chosen {
            let frame = self.data.plane.frame();
            self.data.edge_path = path
                .points
                .iter()
                .map(|p| {
                    let l = frame.local(*p);
                    [l.x, l.y, l.z]
                })
                .collect();
            self.data.edge_corners = path.corners;
        }
        if !self.data.edge_path.is_empty() {
            ui.horizontal(|ui| {
                ui.label(tf!(
                    "edge path: {} points, {} corners",
                    self.data.edge_path.len(),
                    self.data.edge_corners.len()
                ));
                if ui.small_button(tr("clear")).clicked() {
                    self.data.edge_path.clear();
                    self.data.edge_corners.clear();
                }
            });
        }
        ui.separator();
        ui.label(tr("3D path (optional, replaces the sketched chain)"))
            .on_hover_text(tr(
                "profile around the first point; z = along the plane normal",
            ));
        path3_editor(ui, &mut self.data.path3);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every name and hint of the sketch's ribbon has its Turkish; no two share a key.
    #[test]
    fn the_sketch_ribbon_is_translated_and_its_keys_are_its_own() {
        let keys: std::collections::HashSet<&str> =
            crate::i18n::turkish::PAIRS.iter().map(|p| p.0).collect();
        let mut missing: Vec<&str> = Vec::new();
        for x in TOOLS {
            missing.extend([x.2, x.4].into_iter().filter(|t| !keys.contains(t)));
        }
        for x in CONSTRAINTS {
            missing.extend([x.2, x.4].into_iter().filter(|t| !keys.contains(t)));
        }
        assert!(missing.is_empty(), "no Turkish for {missing:?}");
        let mut used: Vec<egui::Key> = TOOLS
            .iter()
            .filter_map(|x| x.3)
            .chain(CONSTRAINTS.iter().filter_map(|x| x.3))
            .chain([egui::Key::D, egui::Key::X, egui::Key::F])
            .collect();
        let n = used.len();
        used.sort();
        used.dedup();
        assert_eq!(used.len(), n, "a key used twice");
    }
}
