//! What is picked moved, turned and scaled together, and the curves of a drawing file added to
//! the sketch.

use super::*;
use crate::i18n::{tf, tr};
use nurbix_solver::{Moving, Similar};

/// How far, round and large the Move button takes what is picked.
#[derive(Clone, Copy, Debug)]
pub(super) struct Shift {
    by: [f64; 2],
    /// Degrees.
    turn: f64,
    scale: f64,
    /// Its window is open: what it does is drawn on the canvas.
    shown: bool,
}

impl Default for Shift {
    fn default() -> Self {
        Self {
            by: [0.0, 0.0],
            turn: 0.0,
            scale: 1.0,
            shown: false,
        }
    }
}

impl SketchSession {
    /// What is picked, as the solver moves it, and the point it is turned and scaled about:
    /// the last point picked beside curves, else the middle.
    fn moving(&self) -> Option<(Moving, [f64; 2])> {
        let c = self.selected_all();
        let mut what = Moving {
            points: Vec::new(),
            lines: c.lines,
            circles: c.circles,
            arcs: c.arcs,
            splines: c.splines,
            ellipses: c.ellipses,
        };
        let points: Vec<Pt> = (self.sel.iter())
            .filter_map(|it| match it {
                Item::P(p) => Some(*p),
                _ => None,
            })
            .collect();
        let centre = (points.last()).filter(|_| points.len() < self.sel.len());
        let centre = centre.map(|p| self.data.sk.point(*p));
        if centre.is_none() {
            what.points = points;
        }
        let about = centre.or_else(|| self.data.sk.middle_of(&what))?;
        Some((what, about))
    }

    fn similar(&self, about: [f64; 2]) -> Similar {
        Similar {
            about,
            scale: self.shift.scale,
            angle: self.shift.turn.to_radians(),
            shift: self.shift.by,
        }
    }

    pub(super) fn move_popup(&mut self, ui: &mut egui::Ui) {
        ui.set_max_width(300.0);
        if self.moving().is_none() {
            ui.weak(tr("select what to move first"));
            return;
        }
        self.shift.shown = true;
        let size = self.picked_size();
        let s = &mut self.shift;
        crate::ui::rows(ui, "sketch-move", |ui| {
            ui.label(tr("Move by"));
            ui.horizontal(|ui| {
                for (v, p) in s.by.iter_mut().zip(["X ", "Y "]) {
                    ui.add(crate::units::len(v).speed(0.1).prefix(p));
                }
            });
            ui.end_row();
            ui.label(tr("Turn"));
            ui.add(egui::DragValue::new(&mut s.turn).speed(1.0).suffix("°"));
            ui.end_row();
            ui.label(tr("Scale"));
            ui.add(
                egui::DragValue::new(&mut s.scale)
                    .speed(0.01)
                    .range(1e-4..=1e4)
                    .max_decimals(6),
            );
            ui.end_row();
            // the size it gets, to be typed as well
            ui.label(tr("Width, height"));
            ui.horizontal(|ui| {
                for full in size {
                    let mut now = full * s.scale;
                    let r = ui.add_enabled(
                        full > 0.0,
                        crate::units::len(&mut now).speed(0.1).range(0.0..=1e9),
                    );
                    if r.changed() && now > 0.0 {
                        s.scale = (now / full).clamp(1e-4, 1e4);
                    }
                }
            });
            ui.end_row();
        });
        ui.weak(tr(
            "turned and scaled about the last point selected with curves, else about their middle",
        ));
        if ui.button(tr("Apply")).clicked() {
            self.move_selection();
            ui.close();
        }
    }

    /// How wide and high what is picked is, as it stands.
    fn picked_size(&self) -> [f64; 2] {
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        let curves = self.sel.iter().any(|it| !matches!(it, Item::P(_)));
        for it in &self.sel {
            if curves && matches!(it, Item::P(_)) {
                continue;
            }
            for p in self.outline(*it) {
                for k in 0..2 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
        }
        [0, 1].map(|k| (hi[k] - lo[k]).max(0.0))
    }

    /// Moves what is picked as the Move button is set.
    fn move_selection(&mut self) {
        let Some((what, about)) = self.moving() else {
            return;
        };
        let by = self.similar(about);
        let before = self.data.sk.clone();
        let gone = self.data.sk.move_by(&what, &by);
        let asked = self.data.sk.clone();
        if !self.data.sk.solve().is_solved() {
            self.data.sk = before;
            self.status = tr("Move: the constraints do not allow it").into();
            return;
        }
        let size = self.picked_size();
        let tol = 1e-5 * size[0].hypot(size[1]).max(1e-3);
        let sk = &self.data.sk;
        let held = (0..sk.num_points()).any(|i| {
            let (p, q) = (sk.point(Pt(i)), asked.point(Pt(i)));
            (p[0] - q[0]).hypot(p[1] - q[1]) > tol
        });
        self.undo.push((before, self.data.picture.clone()));
        self.redo.clear();
        self.shift = Shift::default();
        self.solve();
        if held {
            self.status =
                tr("Move: constraints to the rest of the sketch hold it back or pulled that along")
                    .into();
        } else if gone > 0 {
            self.status = tf!(
                "Moved; {} constraints that no longer fit the turned curves taken off",
                gone
            );
        }
    }

    /// What is picked as it will stand, drawn while the Move window is open.
    pub(super) fn draw_shift(&mut self, painter: &egui::Painter, rect: Rect) {
        if !std::mem::take(&mut self.shift.shown) {
            return;
        }
        let Some((what, about)) = self.moving() else {
            return;
        };
        let by = self.similar(about);
        let col = Color32::from_rgb(90, 200, 170);
        for it in &self.sel {
            if matches!(it, Item::P(_)) && what.points.is_empty() {
                continue;
            }
            let pts: Vec<Pos2> = (self.outline(*it).into_iter())
                .map(|p| self.to_screen(rect, by.at(p)))
                .collect();
            painter.add(egui::Shape::line(pts, Stroke::new(1.5_f32, col)));
        }
        let at = self.to_screen(rect, about);
        for d in [Vec2::new(6.0, 0.0), Vec2::new(0.0, 6.0)] {
            painter.line_segment([at - d, at + d], Stroke::new(1.5_f32, col));
        }
    }

    /// Adds the curves of a drawing to the sketch, in one step, and leaves them picked.
    pub fn add_drawing(&mut self, d: &nurbix_solver::Sketch) {
        self.finish_spline();
        self.pending = Pending::None;
        self.snap();
        let new = self.data.sk.add_drawing(d);
        self.sel = (new.lines.into_iter().map(Item::L))
            .chain(new.circles.into_iter().map(Item::C))
            .chain(new.arcs.into_iter().map(Item::A))
            .chain(new.splines.into_iter().map(Item::S))
            .chain(new.ellipses.into_iter().map(Item::E))
            .collect();
        self.tool = Tool::Select;
        self.solve();
        self.fit();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nurbix_solver::Sketch;

    fn session() -> SketchSession {
        let mut sk = Sketch::new();
        let (a, b) = (sk.add_point(0.0, 0.0), sk.add_point(10.0, 0.0));
        sk.add_line(a, b);
        sk.add_constraint(Constraint::Fixed(a, [0.0, 0.0]));
        sk.add_constraint(Constraint::Horizontal(a, b));
        sk.add_constraint(Constraint::Distance(a, b, 10.0));
        let mut data = SketchData::new(crate::sketch::SketchPlane::Xy);
        data.sk = sk;
        SketchSession::new(data, None, SketchOp::Extrude { depth: 5.0 })
    }

    fn drawing() -> Sketch {
        let mut d = Sketch::new();
        let p = [[1.0, 1.0], [5.0, 1.0], [5.0, 3.0]].map(|p| d.add_point(p[0], p[1]));
        for k in 0..3 {
            d.add_line(p[k], p[(k + 1) % 3]);
        }
        let c = d.add_point(3.0, 9.0);
        d.add_circle(c, 1.0);
        d
    }

    #[test]
    fn a_drawing_is_added_picked_and_then_placed() {
        let mut s = session();
        s.add_drawing(&drawing());
        assert_eq!(s.data.sk.num_lines(), 4);
        assert_eq!(s.sel.len(), 4);
        // 4 by 9: the triangle's foot to the circle's top; made 18 high and moved
        assert_eq!(s.picked_size(), [4.0, 9.0]);
        s.shift.by = [10.0, 0.0];
        s.shift.scale = 2.0;
        s.move_selection();
        let sk = &s.data.sk;
        assert!((sk.radius(Circle(0)) - 2.0).abs() < 1e-9);
        // (about the middle of it, (3, 5.5))
        assert_eq!(sk.point(sk.center(Circle(0))), [13.0, 12.5]);
        assert_eq!(sk.point(Pt(1)), [10.0, 0.0]);
        // one step back undoes the move, one more the drawing
        s.undo_step();
        assert!((s.data.sk.radius(Circle(0)) - 1.0).abs() < 1e-9);
        s.undo_step();
        assert_eq!((s.data.sk.num_lines(), s.data.sk.num_circles()), (1, 0));
    }

    #[test]
    fn a_point_picked_with_curves_is_what_they_turn_about() {
        let mut s = session();
        s.sel = vec![Item::L(Line(0)), Item::P(Pt(0))];
        s.shift.turn = 90.0;
        s.move_selection();
        let p = s.data.sk.point(Pt(1));
        assert!(p[0].abs() < 1e-7 && (p[1] - 10.0).abs() < 1e-7, "{p:?}");
        // level before, upright now
        let kept = s.data.sk.constraints();
        assert!(kept.contains(&Constraint::Vertical(Pt(0), Pt(1))));
        assert!(kept.contains(&Constraint::Distance(Pt(0), Pt(1), 10.0)));
    }
}
