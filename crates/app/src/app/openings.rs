//! Broken-out sections on a drawing: the tool that draws their outline on a view of the sheet,
//! and what is set on them in the Drawing window.

use super::dims::{lies, Hold, Paper};
use super::drawing::{Preview, ACCENT};
use crate::holding::Piece;
use crate::i18n::{tf, tr};
use eframe::egui;
use nurbix_mesh::drawing::placed::Held;
use nurbix_mesh::drawing::{freehand, within_outline, Drawn, Opening, Setup, Shown, Side, View};

type P2 = [f64; 2];

/// The outline being drawn: on which view of which sheet, and its points so far (shares of the
/// view's width and height).
#[derive(Default)]
pub(super) struct Cutter {
    pub sheet: usize,
    pub view: String,
    pub points: Vec<P2>,
}

/// How deep to open the view `v` within the smooth closed line `o`: to the axis of the round
/// hole or shaft lying across the view of which most is in it. A world coordinate.
fn depth_of(v: &View, o: &[P2], near: &[Hold]) -> Option<f64> {
    let flat = |p: nurbix_nurbs::Vec3| [p.dot(v.right), p.dot(v.up)];
    let sign = (v.dir.x + v.dir.y + v.dir.z).signum();
    let mut best: Option<(f64, f64)> = None;
    for h in near.iter().filter(|h| matches!(h.piece, Piece::Face(_))) {
        let Held::Cylinder { a, b, arc, .. } = &h.held else {
            continue;
        };
        // (not the round of an edge)
        if arc.is_some_and(|(_, sweep)| sweep < 0.9 * std::f64::consts::PI) {
            continue;
        }
        if (*b - *a).dot(v.dir).abs() > 1e-6 * (*b - *a).length() {
            continue;
        }
        let long: f64 = within_outline(o, flat(*a), flat(*b))
            .iter()
            .map(|(p, q)| (p[0] - q[0]).hypot(p[1] - q[1]))
            .sum();
        if long > best.map_or(1e-9, |b| b.0 * (1.0 + 1e-9)) {
            let at = (*a + *b).dot(v.dir) * 0.5 * sign;
            best = Some((long, (at * 1e9).round() / 1e9));
        }
    }
    best.map(|b| b.1)
}

impl Preview {
    /// Begin the outline of a broken-out section on the view `name`, or leave off.
    fn cut_or_not(&mut self, name: &str) {
        let on = |c: &Cutter| c.view == name && c.sheet == self.at;
        if self.cutter.as_ref().is_some_and(on) {
            self.cutter = None;
            return;
        }
        self.cutter = Some(Cutter {
            sheet: self.at,
            view: name.into(),
            points: Vec::new(),
        });
        self.tool = None;
        self.near = Default::default();
    }

    /// The tool that draws the outline of a broken-out section: a click sets a point, one on
    /// the first point (or a double click, or Enter) closes it.
    pub(super) fn cut_open(&mut self, ui: &egui::Ui, on: &Paper, setup: &mut Setup) {
        let Some(tool) = &mut self.cutter else { return };
        let (esc, back, enter) = ui.input(|i| {
            let down = |k| i.key_pressed(k);
            (
                down(egui::Key::Escape),
                down(egui::Key::Backspace),
                down(egui::Key::Enter),
            )
        });
        let there = |v: &&mut Shown| v.name() == tool.view;
        let shown = setup.views.iter_mut().find(there);
        let (Some(shown), true) = (shown, tool.sheet == self.at) else {
            self.cutter = None;
            return;
        };
        if esc {
            // first the points are let go, then the tool
            if tool.points.is_empty() {
                self.cutter = None;
            } else {
                tool.points.clear();
            }
            return;
        }
        if back {
            tool.points.pop();
        }
        let Some((views, _)) = &self.views else {
            return;
        };
        let Some((v, o, s)) = lies(views, &self.sheet, &tool.view) else {
            return;
        };
        let size = [0, 1].map(|k| (v.max[k] - v.min[k]).max(1e-9));
        // shares, and the view's own coordinates of one
        let share = |p: P2| [0, 1].map(|k| (p[k] - o[k]) / (s * size[k]));
        let own = |p: &P2| [0, 1].map(|k| v.min[k] + p[k] * size[k]);
        let at = |p: &P2| (on.to)([0, 1].map(|k| o[k] + (p[k] - v.min[k]) * s));
        let pointer = on.resp.hover_pos();
        if pointer.is_some() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
        }
        let first = tool.points.first().map(|p| at(&own(p)));
        let closing =
            tool.points.len() > 2 && (first.zip(pointer)).is_some_and(|(a, b)| a.distance(b) < 9.0);
        let double = on.resp.double_clicked();
        let clicked = on.resp.clicked();
        if let Some(p) = pointer.filter(|_| clicked && !closing && !double) {
            tool.points.push(share((on.from)(p)));
        }
        // the line as it would come out: with the pointer as its next point
        let mut points: Vec<P2> = tool.points.iter().map(own).collect();
        let done = (enter || double || (clicked && closing)) && points.len() > 2;
        if let Some(p) = pointer.filter(|_| !done && !closing && !clicked) {
            points.push(own(&share((on.from)(p))));
        }
        let smooth = freehand(&points);
        if let Some(smooth) = smooth.as_ref().filter(|_| done) {
            let near = self.near.of(&v.name);
            shown.open.push(Opening {
                outline: std::mem::take(&mut tool.points),
                depth: depth_of(v, smooth, near),
            });
            self.cutter = None;
            return;
        }
        // (one that crosses itself opens nothing)
        let colour = match smooth.is_some() || points.len() < 3 {
            true => ACCENT,
            false => ui.visuals().error_fg_color,
        };
        let mut line: Vec<egui::Pos2> = smooth.as_ref().unwrap_or(&points).iter().map(at).collect();
        line.extend(line.first().copied());
        let stroke = egui::Stroke::new(1.8, colour);
        on.painter.add(egui::Shape::line(line, stroke));
        for (i, p) in tool.points.iter().enumerate() {
            let r = if i == 0 && closing { 6.0 } else { 3.5 };
            on.painter.circle_filled(at(&own(p)), r, colour);
        }
    }
}

/// A side of the model in the list of views: its broken-out sections.
pub(super) fn openings_ui(ui: &mut egui::Ui, v: &mut Shown, p: &mut Preview) {
    let name = v.name();
    let Drawn::Side(side) = v.drawn else { return };
    let on = p.cutter.as_ref().filter(|c| c.view == name);
    let points = on.map(|c| c.points.len());
    if ui
        .add(egui::Button::new(tr("Broken-out section")).selected(points.is_some()))
        .on_hover_text(tr(
            "open a piece of this view down to a depth: click round it on the sheet; what is cut there is hatched, the rest stays as it is",
        ))
        .clicked()
    {
        p.cut_or_not(&name);
    }
    if let Some(n) = points {
        ui.weak(match n {
            0..=2 => tr("Click points round the piece to open (Esc ends)"),
            _ => tr("Click the first point again, or press Enter, to close the line"),
        });
    }
    let mut gone = None;
    for (i, o) in v.open.iter_mut().enumerate() {
        ui.horizontal_wrapped(|ui| {
            if ui
                .small_button("×")
                .on_hover_text(tr("take the broken-out section off"))
                .clicked()
            {
                gone = Some(i);
            }
            ui.label(tf!("opened {}, down to", i + 1));
            let mut middle = o.depth.is_none();
            ui.checkbox(&mut middle, tr("the middle"));
            if middle {
                o.depth = None;
            } else {
                let at = o.depth.get_or_insert(0.0);
                ui.label(match side {
                    Side::Top | Side::Bottom => "Z",
                    Side::Left | Side::Right => "X",
                    _ => "Y",
                });
                ui.add(egui::DragValue::new(at).speed(0.5).max_decimals(3));
            }
        });
    }
    if let Some(i) = gone {
        v.open.remove(i);
    }
    let made = p.views.as_ref().map_or(&[][..], |(views, _)| views);
    let refused = made.iter().any(|m| m.name == name && m.refused);
    if refused && !v.open.is_empty() {
        ui.colored_label(
            ui.visuals().warn_fg_color,
            tr("This piece cannot be opened: a body of triangles is in the way, or its line crosses itself"),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::drawing::{drawing_views_of, held_of, sheet_of};
    use crate::model::{refresh_cache, BuiltCache, Geometry, Operand};
    use egui::{pos2, Event, Modifiers, PointerButton, Pos2, RawInput, Rect};
    use nurbix_brep::Xform;
    use nurbix_mesh::drawing::Drawing;

    /// A block of 40 × 30 × 20 with a bore of 10 across it, its axis at x = 20, y = 12.
    fn bored() -> crate::model::Body {
        let at = |x: f64, y: f64, z: f64| Xform {
            t: nurbix_nurbs::Vec3::new(x, y, z),
            ..Xform::IDENTITY
        };
        crate::holding::body(
            1,
            Geometry::Boolean {
                op: nurbix_mesh::csg::BoolOp::Subtract,
                a: std::sync::Arc::new(Operand {
                    geom: Geometry::Box {
                        sx: 40.0,
                        sy: 30.0,
                        sz: 20.0,
                    },
                    xf: Xform::IDENTITY,
                }),
                b: std::sync::Arc::new(Operand {
                    geom: Geometry::Cylinder { r: 5.0, h: 40.0 },
                    xf: at(20.0, 12.0, -10.0),
                }),
            },
        )
    }

    #[test]
    fn clicks_round_a_piece_open_it_down_to_the_axis_of_the_hole_in_it() {
        let bodies = vec![bored()];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let part = cache.get(1).unwrap().part.clone().unwrap();
        let mut drawing = Drawing::default();
        drawing.sheets[0].bare = true;
        let mut p = Preview::default();
        (p.made_of, p.views) = ("1".into(), drawing_views_of(&bodies, &cache, &drawing, 0));
        let ctx = egui::Context::default();
        let area = Rect::from_min_size(Pos2::ZERO, egui::vec2(1200.0, 900.0));
        let mut time = 0.0;
        let mut frame = |p: &mut Preview, drawing: &mut Drawing, events: Vec<Event>| {
            // (quick enough for a click, too slow for a double one)
            time += 0.35;
            p.near_up_to_date(&bodies, &cache, drawing);
            let (views, ann) = p.views.clone().unwrap();
            p.held = held_of(&bodies, &cache, &drawing.sheets[0]);
            p.sheet = sheet_of(&views, &ann, drawing, 0, "t", &p.held, &p.given);
            let input = RawInput {
                screen_rect: Some(area),
                time: Some(time),
                events,
                ..Default::default()
            };
            let key = |id: u64, piece: Piece| crate::holding::target(id, &part, piece);
            let mut out = ctx.run_ui(input, |ui| {
                egui::CentralPanel::default()
                    .frame(egui::Frame::NONE)
                    .show(ui, |ui| p.show(ui, &mut drawing.sheets[0], &key));
            });
            out.textures_delta.clear();
        };
        frame(&mut p, &mut drawing, Vec::new());
        // a place of the front view (its own mm) on the screen
        let (w, h) = (p.sheet.width as f32, p.sheet.height as f32);
        let k = (1196.0 / w).min(896.0 / h);
        let front = p.sheet.frames.iter().find(|f| f.name == "Front").unwrap();
        let (o, s) = (front.min, (front.max[0] - front.min[0]) / 40.0);
        let on = |[x, y]: [f64; 2]| {
            let (x, y) = ((o[0] + x * s) as f32, (o[1] + y * s) as f32);
            pos2(600.0 + (x - 0.5 * w) * k, 450.0 - (y - 0.5 * h) * k)
        };
        let press = |at: Pos2, pressed: bool| Event::PointerButton {
            pos: at,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        let tap = |key: egui::Key| Event::Key {
            key,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: Modifiers::NONE,
        };
        let mut click = |p: &mut Preview, d: &mut Drawing, at: Pos2| {
            frame(p, d, vec![Event::PointerMoved(at)]);
            frame(p, d, vec![press(at, true)]);
            frame(p, d, vec![press(at, false)]);
        };
        let round = [[8.0, 4.0], [30.0, 3.0], [32.0, 15.0], [10.0, 16.0]];
        p.cut_or_not("Front");
        for at in round {
            click(&mut p, &mut drawing, on(at));
        }
        assert_eq!(p.cutter.as_ref().map(|c| c.points.len()), Some(4));
        assert!(drawing.sheets[0].views[0].open.is_empty());
        // on the first point again: closed, as deep as the bore's axis
        click(&mut p, &mut drawing, on(round[0]));
        let open = drawing.sheets[0].views[0].open.clone();
        assert!(p.cutter.is_none() && open.len() == 1, "{open:?}");
        assert_eq!(open[0].depth, Some(12.0));
        assert!((open[0].outline[1][0] - 0.75).abs() < 0.01, "{open:?}");
        let (views, _) = drawing_views_of(&bodies, &cache, &drawing, 0).unwrap();
        assert!(!views[0].refused && !views[0].regions.iter().all(Vec::is_empty));
        // beside the bore: the middle; Enter closes, Backspace takes a point back, Esc ends
        p.cut_or_not("Front");
        for at in [
            [2.0, 3.0],
            [10.0, 3.0],
            [10.0, 9.0],
            [11.0, 11.0],
            [2.0, 9.0],
        ] {
            click(&mut p, &mut drawing, on(at));
        }
        frame(&mut p, &mut drawing, vec![tap(egui::Key::Backspace)]);
        frame(&mut p, &mut drawing, vec![tap(egui::Key::Enter)]);
        let open = &drawing.sheets[0].views[0].open;
        assert_eq!(
            (open.len(), open[1].outline.len(), open[1].depth),
            (2, 4, None)
        );
        p.cut_or_not("Front");
        frame(&mut p, &mut drawing, vec![tap(egui::Key::Escape)]);
        assert!(p.cutter.is_none());
    }
}
