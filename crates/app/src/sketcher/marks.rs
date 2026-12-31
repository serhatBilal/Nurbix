//! What is drawn over the sketch's curves: the dimensions (with their lines and arrows, a
//! double click types a new value) and the constraints' signs; and what helps while drawing:
//! lines snapped level or upright, points caught by the origin, a box to pick with.

use super::*;
use crate::ui::icons::{self, Icon};

/// How near level or upright (degrees) a line drawn is taken to be meant so.
const SNAP_ANGLE: f64 = 3.0;

/// A dimension's value being typed on the canvas.
pub(super) struct Typing {
    constraint: usize,
    text: String,
    at: Pos2,
    fresh: bool,
}

/// Which way a line being drawn has snapped.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Level {
    Horizontal,
    Vertical,
}

/// `w` level with `from` or straight above it, when it is nearly so.
pub(super) fn level(from: [f64; 2], w: [f64; 2]) -> Option<([f64; 2], Level)> {
    let d = [w[0] - from[0], w[1] - from[1]];
    let near = SNAP_ANGLE.to_radians().tan();
    if d[0].abs() < 1e-12 && d[1].abs() < 1e-12 {
        None
    } else if d[1].abs() <= near * d[0].abs() {
        Some(([w[0], from[1]], Level::Horizontal))
    } else if d[0].abs() <= near * d[1].abs() {
        Some(([from[0], w[1]], Level::Vertical))
    } else {
        None
    }
}

/// Whether the segment `a`–`b` meets the box `lo`–`hi` (Liang–Barsky).
fn meets_box(a: [f64; 2], b: [f64; 2], lo: [f64; 2], hi: [f64; 2]) -> bool {
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for k in 0..2 {
        let d = b[k] - a[k];
        if d.abs() < 1e-300 {
            if a[k] < lo[k] || a[k] > hi[k] {
                return false;
            }
            continue;
        }
        let (u, v) = ((lo[k] - a[k]) / d, (hi[k] - a[k]) / d);
        t0 = t0.max(u.min(v));
        t1 = t1.min(u.max(v));
    }
    t0 <= t1
}

/// Whether two dimension lines run along each other with their numbers in each other's way.
fn on_one_another(a: (Pos2, Pos2), b: (Pos2, Pos2)) -> bool {
    let d = a.1 - a.0;
    let l = d.length().max(1e-6);
    let (u, n) = (d / l, Vec2::new(-d.y, d.x) / l);
    let e = b.1 - b.0;
    if e.dot(n).abs() > 0.2 * e.length() {
        return false;
    }
    let (s, t) = ((b.0 - a.0).dot(u), (b.1 - a.0).dot(u));
    let off = (b.0 - a.0).dot(n).abs().min((b.1 - a.0).dot(n).abs());
    off < 18.0 && s.min(t) < l - 2.0 && s.max(t) > 2.0
}

impl SketchSession {
    /// Where the pointer draws: on the point or the origin it is near, else level with or
    /// straight above the line's start when nearly so.
    pub(super) fn aimed(&self, w: [f64; 2]) -> ([f64; 2], Option<Level>) {
        if self.tool == Tool::Select || matches!(self.tool, Tool::Trim | Tool::Extend | Tool::Split)
        {
            return (w, None);
        }
        if let Some(p) = self.nearest_point(w, 9.0) {
            return (self.data.sk.point(p), None);
        }
        if w[0].hypot(w[1]) * self.scale <= 9.0 {
            return ([0.0, 0.0], None);
        }
        let from = match &self.pending {
            Pending::Line(a) if self.tool == Tool::Line => Some(self.data.sk.point(*a)),
            _ => None,
        };
        if let Some(caught) = self.caught(w, from) {
            return caught;
        }
        if let (Tool::Line, Pending::Line(a)) = (self.tool, &self.pending) {
            if let Some((p, l)) = level(self.data.sk.point(*a), w) {
                return (p, Some(l));
            }
        }
        (w, None)
    }

    /// A click of a drawing tool at the pointer, with what the aim says of it: a new line
    /// snapped level or upright is kept so, a new point on the origin stays on it.
    pub(super) fn draw_click(&mut self, w: [f64; 2], multi: bool) {
        let (at, snapped) = self.aimed(w);
        let (points, lines) = (self.data.sk.num_points(), self.data.sk.num_lines());
        self.click(at, multi);
        let mut kept = false;
        if let (Some(l), true) = (snapped, self.data.sk.num_lines() == lines + 1) {
            let (a, b) = self.data.sk.line_points(Line(lines));
            self.data.sk.add_constraint(match l {
                Level::Horizontal => Constraint::Horizontal(a, b),
                Level::Vertical => Constraint::Vertical(a, b),
            });
            kept = true;
        }
        for i in points..self.data.sk.num_points() {
            if self.data.sk.point(Pt(i)) == [0.0, 0.0] {
                self.data
                    .sk
                    .add_constraint(Constraint::Fixed(Pt(i), [0.0, 0.0]));
                kept = true;
            }
        }
        if kept {
            self.solve();
            // (what is already held is not said twice)
            if !self.diag.redundant.is_empty() {
                let last = self.data.sk.constraints().len() - 1;
                if self.diag.redundant.contains(&last) {
                    self.data.sk.remove_constraint(last);
                    self.solve();
                }
            }
        }
    }

    /// A curve or point of the sketch as a chain of points.
    pub(super) fn outline(&self, it: Item) -> Vec<[f64; 2]> {
        let sk = &self.data.sk;
        let round = |o: [f64; 2], r: f64, a0: f64, sweep: f64| {
            (0..=48)
                .map(|k| {
                    let t = a0 + sweep * k as f64 / 48.0;
                    [o[0] + r * t.cos(), o[1] + r * t.sin()]
                })
                .collect()
        };
        match it {
            Item::P(p) => vec![sk.point(p), sk.point(p)],
            Item::L(l) => {
                let (a, b) = sk.line_points(l);
                vec![sk.point(a), sk.point(b)]
            }
            Item::C(c) => round(sk.point(sk.center(c)), sk.radius(c).abs(), 0.0, 2.0 * PI),
            Item::A(a) => {
                let (c, s, e) = sk.arc_points(a);
                let (o, s, e) = (sk.point(c), sk.point(s), sk.point(e));
                let ang = |p: [f64; 2]| (p[1] - o[1]).atan2(p[0] - o[0]);
                let sweep = (ang(e) - ang(s)).rem_euclid(2.0 * PI);
                round(o, sk.arc_radius(a), ang(s), sweep)
            }
            Item::S(s) => crate::sketch::spline_polyline(sk, s, 24),
            Item::E(e) => (0..=96)
                .map(|k| crate::sketch::ellipse_at(sk, e, 2.0 * PI * k as f64 / 96.0).0)
                .collect(),
        }
    }

    /// Picks what a box drawn from `a` to `b` holds: to the right what lies wholly inside, to
    /// the left all it touches. `add` keeps what was picked before.
    pub(super) fn pick_box(&mut self, a: [f64; 2], b: [f64; 2], add: bool) {
        let touch = b[0] < a[0];
        let lo = [a[0].min(b[0]), a[1].min(b[1])];
        let hi = [a[0].max(b[0]), a[1].max(b[1])];
        let inside = |p: &[f64; 2]| (0..2).all(|k| p[k] >= lo[k] && p[k] <= hi[k]);
        let sk = &self.data.sk;
        let all = (0..sk.num_lines())
            .map(|i| Item::L(Line(i)))
            .chain((0..sk.num_circles()).map(|i| Item::C(Circle(i))))
            .chain((0..sk.num_arcs()).map(|i| Item::A(ArcId(i))))
            .chain((0..sk.num_splines()).map(|i| Item::S(SplineId(i))))
            .chain((0..sk.num_ellipses()).map(|i| Item::E(EllipseId(i))));
        let picked: Vec<Item> = all
            .filter(|it| {
                let pts = self.outline(*it);
                if touch {
                    pts.windows(2).any(|s| meets_box(s[0], s[1], lo, hi))
                } else {
                    !pts.is_empty() && pts.iter().all(inside)
                }
            })
            .collect();
        if !add {
            self.sel.clear();
        }
        for it in picked {
            if !self.sel.contains(&it) {
                self.sel.push(it);
            }
        }
    }

    /// The dimensions and the constraints' signs over the curves; takes the clicks on them.
    pub(super) fn draw_marks(&mut self, ui: &mut egui::Ui, painter: &egui::Painter, rect: Rect) {
        let pal = crate::ui::palette(ui.ctx());
        let pointer = ui
            .input(|i| i.pointer.hover_pos())
            .filter(|p| rect.contains(*p));
        let mut open = None;
        let mut picked = None;
        let mut signs: Vec<Pos2> = Vec::new();
        let out = self.dimension_rows(rect);
        for i in 0..self.data.sk.constraints().len() {
            let c = self.data.sk.constraints()[i];
            let bad = self.diag.conflicting.contains(&i);
            if let Some((v, unit, at)) = self.dimension_label(&c) {
                let reference = self.data.sk.is_reference(i);
                let col = if bad {
                    pal.danger
                } else if reference {
                    pal.text_faint
                } else {
                    pal.warn
                };
                let mid = self
                    .dimension_lines(painter, rect, &c, col, out[i])
                    .unwrap_or(self.to_screen(rect, at) + Vec2::new(14.0, -14.0));
                let shown = match unit {
                    "°" => format!("{}°", crate::units::number(v, 6)),
                    " R" => format!("R{}", crate::units::place(v)),
                    _ => crate::units::place(v),
                };
                let driven = self.data.sk.expr(i).is_some();
                let shown = match (reference, driven) {
                    (true, _) => format!("({shown})"),
                    (_, true) => format!("ƒ {shown}"),
                    _ => shown,
                };
                let galley = painter.layout_no_wrap(shown, egui::FontId::proportional(12.5), col);
                let r = Rect::from_center_size(mid, galley.size() + Vec2::new(8.0, 3.0));
                let over = pointer.is_some_and(|p| r.contains(p));
                painter.rect_filled(r, 4.0, if over { pal.surface_hover } else { pal.canvas });
                painter.galley(r.center() - galley.size() * 0.5, galley, col);
                if over && self.tool == Tool::Select {
                    ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
                    if !reference
                        && ui.input(|i| {
                            i.pointer
                                .button_double_clicked(egui::PointerButton::Primary)
                        })
                    {
                        open = Some((i, r.center()));
                    }
                }
                continue;
            }
            let Some((icon, places)) = self.sign_of(&c) else {
                continue;
            };
            for w in places {
                // beside the curve, and beside the signs already there
                let mut at = self.to_screen(rect, w) + Vec2::new(12.0, 12.0);
                while signs.iter().any(|s| (*s - at).length() < 15.0) {
                    at.x += 17.0;
                }
                signs.push(at);
                let r = Rect::from_center_size(at, Vec2::splat(16.0));
                let over = pointer.is_some_and(|p| r.contains(p));
                let chosen = self.picked_sign == Some(i);
                let fill = if chosen { pal.accent_soft } else { pal.surface };
                painter.rect_filled(r, 4.0, fill.gamma_multiply(0.9));
                let ink = if bad {
                    pal.danger
                } else if over || chosen {
                    pal.accent
                } else {
                    pal.text_dim
                };
                icons::paint(painter, r.shrink(2.5), icon, ink);
                if over {
                    painter.text(
                        r.right_top() + Vec2::new(6.0, -2.0),
                        egui::Align2::LEFT_BOTTOM,
                        tr(&describe(&c)),
                        egui::FontId::proportional(12.0),
                        pal.text,
                    );
                    if ui.input(|i| i.pointer.primary_clicked()) && self.tool == Tool::Select {
                        picked = Some(i);
                    }
                }
            }
        }
        if picked.is_some() {
            self.picked_sign = picked;
            self.sel.clear();
        } else if ui.input(|i| i.pointer.primary_clicked()) && pointer.is_some() {
            self.picked_sign = None;
        }
        if let Some((i, at)) = open {
            self.type_dimension(i, at);
        }
        if let Some(i) = self.type_next.take() {
            let c = self.data.sk.constraints().get(i).copied();
            if let Some((_, _, at)) = c.and_then(|c| self.dimension_label(&c)) {
                let at = self.to_screen(rect, at);
                self.type_dimension(i, at);
            }
        }
        self.typing_ui(ui, rect);
    }

    /// Opens the field typing dimension `i`.
    fn type_dimension(&mut self, i: usize, at: Pos2) {
        let c = self.data.sk.constraints()[i];
        let Some((v, unit, _)) = self.dimension_label(&c) else {
            return;
        };
        let text = match self.data.sk.expr(i) {
            Some(e) => e.to_string(),
            None if unit == "°" => format!("{}", crate::units::tidy(v)),
            None => crate::units::place(v).replace('\u{2009}', ""),
        };
        self.typing = Some(Typing {
            constraint: i,
            text,
            at,
            fresh: true,
        });
    }

    /// The field of the dimension being typed: Enter takes the value, Escape leaves it.
    fn typing_ui(&mut self, ui: &mut egui::Ui, rect: Rect) {
        let Some(mut t) = self.typing.take() else {
            return;
        };
        if t.constraint >= self.data.sk.constraints().len() {
            return;
        }
        let (mut take, mut leave) = (false, false);
        egui::Area::new(egui::Id::unique("sketch-typing"))
            .fixed_pos(t.at - Vec2::new(60.0, 16.0))
            .constrain_to(rect)
            .order(egui::Order::Foreground)
            .fade_in(false)
            .show(ui.ctx(), |ui| {
                egui::Frame::popup(ui.style()).show(ui, |ui| {
                    let mut out = egui::TextEdit::singleline(&mut t.text)
                        .desired_width(110.0)
                        .show(ui);
                    if t.fresh {
                        t.fresh = false;
                        out.response.request_focus();
                        let end = egui::text::CCursor::new(t.text.chars().count());
                        out.state
                            .cursor
                            .set_char_range(Some(egui::text::CCursorRange::two(
                                egui::text::CCursor::new(0),
                                end,
                            )));
                        out.state.store(ui.ctx(), out.response.id);
                    } else if out.response.lost_focus() {
                        take = !ui.input(|i| i.key_pressed(egui::Key::Escape));
                        leave = !take;
                    }
                    out.response
                        .response
                        .on_hover_text(tr("a number, a sum, or an expression of the parameters"));
                });
            });
        if take {
            let before = self.spread(rect);
            self.set_dimension(t.constraint, &t.text);
            // a drawing in full view stays so: its first size may make it many times larger, or
            // smaller
            let after = self.spread(rect);
            if rect.contains_rect(before)
                && (!rect.contains_rect(after)
                    || after.size().max_elem() < 0.2 * before.size().max_elem())
            {
                self.fit();
            }
        } else if !leave {
            self.typing = Some(t);
        }
    }

    /// Dimension `i` set to what was typed: a value, else an expression of the parameters.
    pub(super) fn set_dimension(&mut self, i: usize, text: &str) {
        let text = text.trim();
        let angle = matches!(self.data.sk.constraints()[i], Constraint::Angle(..));
        let value = if angle {
            crate::expr::eval(text.trim_end_matches('°'), &Default::default()).ok()
        } else {
            crate::units::parse(text)
        };
        let (value, expr) = match value {
            Some(v) => (v, None),
            None => match crate::expr::eval(text, &self.params) {
                Ok(v) => (v, Some(text.to_string())),
                Err(why) => {
                    self.status = tf!("Not a value: {}", why);
                    return;
                }
            },
        };
        self.snap();
        let before = self.data.sk.clone();
        self.data.sk.set_expr(i, expr);
        // (the solver holds angles in radians and a distance to a line with its side)
        let c = self.data.sk.constraints()[i];
        let drawn = self.dimension_label(&c).map_or(0.0, |(v, ..)| v.abs());
        let scaled = self.first
            && !angle
            && drawn > 0.0
            && value > 0.0
            && self.data.sk.scale_with(i, value / drawn);
        if let Some(p) = self.data.picture.as_mut().filter(|_| scaled) {
            // (what was drawn over it stays on it)
            p.grow(value / drawn);
        }
        match c {
            _ if scaled => {}
            Constraint::Angle(a, b, _) => self
                .data
                .sk
                .set_constraint(i, Constraint::Angle(a, b, value.to_radians())),
            Constraint::PointLineDistance(p, l, d) => self.data.sk.set_constraint(
                i,
                Constraint::PointLineDistance(p, l, value.abs().copysign(d)),
            ),
            _ => {
                self.data.sk.set_value(i, value);
            }
        }
        if matches!(self.data.sk.solve(), Status::Failed { .. }) {
            self.data.sk = before;
            self.solve();
            self.status =
                tr("The sketch cannot take this value: it conflicts with the others").into();
        } else {
            self.solve();
        }
    }

    /// Where a dimension between two points stands, `out` pixels off them on the outside of the
    /// sketch: the points, and the ends of its line.
    fn straight_dimension(&self, rect: Rect, c: &Constraint, out: f32) -> Option<[Pos2; 4]> {
        let sk = &self.data.sk;
        let at = |p: Pt| self.to_screen(rect, sk.point(p));
        let centre = {
            let n = sk.num_points().max(1);
            let s = (0..sk.num_points()).fold(Vec2::ZERO, |s, i| s + at(Pt(i)).to_vec2());
            (s / n as f32).to_pos2()
        };
        Some(match *c {
            Constraint::Distance(a, b, _) => {
                let (a, b) = (at(a), at(b));
                let d = b - a;
                if d.length() < 1.0 {
                    return None;
                }
                let mut n = Vec2::new(-d.y, d.x) / d.length();
                if (a + d * 0.5 - centre).dot(n) < 0.0 {
                    n = -n;
                }
                [a, b, a + n * out, b + n * out]
            }
            Constraint::HorizontalDistance(a, b, _) => {
                let (a, b) = (at(a), at(b));
                let y = if (a.y + b.y) * 0.5 < centre.y {
                    a.y.min(b.y) - out
                } else {
                    a.y.max(b.y) + out
                };
                [a, b, Pos2::new(a.x, y), Pos2::new(b.x, y)]
            }
            Constraint::VerticalDistance(a, b, _) => {
                let (a, b) = (at(a), at(b));
                let x = if (a.x + b.x) * 0.5 < centre.x {
                    a.x.min(b.x) - out
                } else {
                    a.x.max(b.x) + out
                };
                [a, b, Pos2::new(x, a.y), Pos2::new(x, b.y)]
            }
            _ => return None,
        })
    }

    /// How far out each constraint's dimension stands: the shorter nearer, none on another.
    fn dimension_rows(&self, rect: Rect) -> Vec<f32> {
        const FIRST: f32 = 26.0;
        const ROW: f32 = 24.0;
        let cs = self.data.sk.constraints();
        let mut out = vec![FIRST; cs.len()];
        let mut order: Vec<(f32, usize)> = cs
            .iter()
            .enumerate()
            .filter_map(|(i, c)| {
                let [_, _, p, q] = self.straight_dimension(rect, c, FIRST)?;
                Some(((q - p).length(), i))
            })
            .collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut taken: Vec<(Pos2, Pos2)> = Vec::new();
        for (_, i) in order {
            for k in 0..8 {
                let o = FIRST + ROW * k as f32;
                let Some([_, _, p, q]) = self.straight_dimension(rect, &cs[i], o) else {
                    break;
                };
                if k < 7 && taken.iter().any(|t| on_one_another(*t, (p, q))) {
                    continue;
                }
                out[i] = o;
                taken.push((p, q));
                break;
            }
        }
        out
    }

    /// The lines and arrows of a dimension; returns where its number goes.
    fn dimension_lines(
        &self,
        painter: &egui::Painter,
        rect: Rect,
        c: &Constraint,
        col: Color32,
        out: f32,
    ) -> Option<Pos2> {
        let sk = &self.data.sk;
        let thin = Stroke::new(1.0_f32, col);
        let at = |p: [f64; 2]| self.to_screen(rect, p);
        let arrow = |tip: Pos2, dir: Vec2| {
            let side = Vec2::new(-dir.y, dir.x);
            painter.add(egui::Shape::convex_polygon(
                vec![
                    tip,
                    tip - dir * 8.0 + side * 2.7,
                    tip - dir * 8.0 - side * 2.7,
                ],
                col,
                Stroke::NONE,
            ));
        };
        // a line between `p` and `q` with arrows out to both and lines from the points there
        let across = |a: Pos2, b: Pos2, p: Pos2, q: Pos2| {
            let d = q - p;
            for (from, to) in [(a, p), (b, q)] {
                let e = to - from;
                if e.length() > 4.0 {
                    let u = e.normalized();
                    painter.line_segment([from + u * 3.0, to + u * 4.0], thin.linear_multiply(0.6));
                }
            }
            painter.line_segment([p, q], thin);
            if d.length() > 22.0 {
                let u = d.normalized();
                arrow(q, u);
                arrow(p, -u);
            }
            p + d * 0.5
        };
        if let Some([a, b, p, q]) = self.straight_dimension(rect, c, out) {
            return Some(across(a, b, p, q));
        }
        match *c {
            Constraint::PointLineDistance(p, l, _) => {
                let (a, b) = sk.line_points(l);
                let (a, b, p) = (sk.point(a), sk.point(b), sk.point(p));
                let d = [b[0] - a[0], b[1] - a[1]];
                let l2 = (d[0] * d[0] + d[1] * d[1]).max(1e-300);
                let t = ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l2;
                let foot = at([a[0] + t * d[0], a[1] + t * d[1]]);
                Some(across(at(p), foot, at(p), foot))
            }
            Constraint::Radius(c, r) => {
                let o = sk.point(sk.center(c));
                let k = std::f64::consts::FRAC_1_SQRT_2 * r;
                let (o, tip) = (at(o), at([o[0] + k, o[1] + k]));
                painter.line_segment([o, tip], thin);
                if (tip - o).length() > 10.0 {
                    arrow(tip, (tip - o).normalized());
                }
                Some(o + (tip - o) * 0.55)
            }
            Constraint::ArcRadius(a, r) => {
                let (c, s, e) = sk.arc_points(a);
                let (o, s, e) = (sk.point(c), sk.point(s), sk.point(e));
                let ang = |p: [f64; 2]| (p[1] - o[1]).atan2(p[0] - o[0]);
                let mid = ang(s) + 0.5 * (ang(e) - ang(s)).rem_euclid(2.0 * PI);
                let (o, tip) = (at(o), at([o[0] + r * mid.cos(), o[1] + r * mid.sin()]));
                painter.line_segment([o, tip], thin);
                if (tip - o).length() > 10.0 {
                    arrow(tip, (tip - o).normalized());
                }
                Some(o + (tip - o) * 0.55)
            }
            Constraint::Angle(l, m, _) => {
                let ends = |l: Line| {
                    let (a, b) = sk.line_points(l);
                    (sk.point(a), sk.point(b))
                };
                let ((a, b), (c, d)) = (ends(l), ends(m));
                let (u, v) = ([b[0] - a[0], b[1] - a[1]], [d[0] - c[0], d[1] - c[1]]);
                let cross = u[0] * v[1] - u[1] * v[0];
                if cross.abs() < 1e-12 {
                    return None;
                }
                let t = ((c[0] - a[0]) * v[1] - (c[1] - a[1]) * v[0]) / cross;
                let o = [a[0] + t * u[0], a[1] + t * u[1]];
                // from the first line's direction to the second's, the short way
                let a0 = u[1].atan2(u[0]);
                let sweep = cross.atan2(u[0] * v[0] + u[1] * v[1]);
                let r = 38.0 / self.scale;
                let p = |s: f64| {
                    let t = a0 + sweep * s;
                    at([o[0] + r * t.cos(), o[1] + r * t.sin()])
                };
                let arc: Vec<Pos2> = (0..=24).map(|k| p(k as f64 / 24.0)).collect();
                painter.add(egui::Shape::line(arc, thin));
                let o = at(o);
                Some(o + (p(0.5) - o) * 1.55)
            }
            _ => None,
        }
    }

    /// A constraint's sign, and the points of the sketch it stands beside.
    fn sign_of(&self, c: &Constraint) -> Option<(Icon, Vec<[f64; 2]>)> {
        let sk = &self.data.sk;
        let between = |a: Pt, b: Pt| {
            let (p, q) = (sk.point(a), sk.point(b));
            [(p[0] + q[0]) * 0.5, (p[1] + q[1]) * 0.5]
        };
        let line = |l: Line| {
            let (a, b) = sk.line_points(l);
            between(a, b)
        };
        // on a circle's right, lower side
        let ring = |c: Circle| {
            let (o, k) = (sk.point(sk.center(c)), 0.7 * sk.radius(c));
            [o[0] + k, o[1] - k]
        };
        Some(match *c {
            Constraint::Horizontal(a, b) => (Icon::SkHorizontal, vec![between(a, b)]),
            Constraint::Vertical(a, b) => (Icon::SkVertical, vec![between(a, b)]),
            Constraint::Fixed(p, _) => (Icon::SkFixed, vec![sk.point(p)]),
            Constraint::Coincident(p, _) => (Icon::SkCoincident, vec![sk.point(p)]),
            Constraint::PointOnLine(p, _) | Constraint::PointOnCircle(p, _) => {
                (Icon::SkOnLine, vec![sk.point(p)])
            }
            Constraint::Midpoint(p, _) => (Icon::SkMidpoint, vec![sk.point(p)]),
            Constraint::Parallel(a, b) => (Icon::SkParallel, vec![line(a), line(b)]),
            Constraint::Perpendicular(a, b) => (Icon::SkPerpendicular, vec![line(a), line(b)]),
            Constraint::EqualLength(a, b) => (Icon::SkEqual, vec![line(a), line(b)]),
            Constraint::EqualRadius(a, b) => (Icon::SkEqual, vec![ring(a), ring(b)]),
            Constraint::Collinear(a, b) => (Icon::SkCollinear, vec![line(a), line(b)]),
            Constraint::Tangent(_, c) => (Icon::SkTangent, vec![ring(c)]),
            Constraint::TangentCircles(a, _, _) => (Icon::SkTangent, vec![ring(a)]),
            Constraint::TangentArcLine(_, a) => {
                (Icon::SkTangent, vec![sk.point(sk.arc_points(a).1)])
            }
            Constraint::Concentric(a, _) => (Icon::SkConcentric, vec![sk.point(sk.center(a))]),
            Constraint::Symmetric(a, b, _) => (Icon::Mirror, vec![sk.point(a), sk.point(b)]),
            _ => return None,
        })
    }
}

/// A stroke of a fainter colour.
trait Faint {
    fn linear_multiply(self, k: f32) -> Stroke;
}

impl Faint for Stroke {
    fn linear_multiply(self, k: f32) -> Stroke {
        Stroke::new(self.width, self.color.gamma_multiply(k))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sketch::SketchPlane;

    fn session() -> SketchSession {
        let mut s = SketchSession::new(
            SketchData::new(SketchPlane::ALL[0]),
            None,
            SketchOp::Extrude { depth: 5.0 },
        );
        s.scale = 30.0;
        s
    }

    #[test]
    fn a_line_nearly_level_is_made_and_kept_level() {
        let mut s = session();
        s.tool = Tool::Line;
        s.draw_click([1.0, 1.0], false);
        s.draw_click([9.0, 1.2], false);
        s.draw_click([9.1, 7.0], false);
        s.draw_click([4.0, 4.0], false);
        let sk = &s.data.sk;
        assert_eq!(sk.num_lines(), 3);
        let c = sk.constraints();
        assert!(matches!(c[0], Constraint::Horizontal(..)), "{c:?}");
        assert!(matches!(c[1], Constraint::Vertical(..)), "{c:?}");
        assert_eq!(c.len(), 2, "the slanted line got a constraint: {c:?}");
        let (a, b) = sk.line_points(Line(0));
        assert!((sk.point(a)[1] - sk.point(b)[1]).abs() < 1e-9);
    }

    #[test]
    fn a_point_drawn_on_the_origin_stays_there() {
        let mut s = session();
        s.tool = Tool::Circle;
        s.draw_click([0.1, -0.1], false);
        s.draw_click([5.0, 0.4], false);
        let sk = &s.data.sk;
        assert_eq!(sk.point(sk.center(Circle(0))), [0.0, 0.0]);
        assert!(matches!(
            sk.constraints()[0],
            Constraint::Fixed(_, [0.0, 0.0])
        ));
    }

    #[test]
    fn dimensions_along_one_side_stand_in_rows() {
        let mut s = session();
        let sk = &mut s.data.sk;
        let p = [
            [0.0, 0.0],
            [80.0, 0.0],
            [80.0, 50.0],
            [30.0, 25.0],
            [60.0, 25.0],
        ]
        .map(|q| sk.add_point(q[0], q[1]));
        sk.add_constraint(Constraint::HorizontalDistance(p[0], p[1], 80.0));
        sk.add_constraint(Constraint::HorizontalDistance(p[0], p[3], 30.0));
        sk.add_constraint(Constraint::VerticalDistance(p[1], p[2], 50.0));
        s.scale = 4.0;
        let rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(800.0, 600.0));
        let out = s.dimension_rows(rect);
        assert!(
            out[0] > out[1],
            "the long one stands on the short one: {out:?}"
        );
        assert_eq!(out[1], out[2]);
    }

    #[test]
    fn a_box_picks_what_is_inside_or_what_it_touches() {
        let mut s = session();
        let sk = &mut s.data.sk;
        for (a, b) in [([1.0, 1.0], [2.0, 2.0]), ([1.0, 1.5], [9.0, 1.5])] {
            let (a, b) = (sk.add_point(a[0], a[1]), sk.add_point(b[0], b[1]));
            sk.add_line(a, b);
        }
        s.pick_box([0.0, 0.0], [3.0, 3.0], false);
        assert_eq!(s.sel, [Item::L(Line(0))]);
        s.pick_box([3.0, 3.0], [0.0, 0.0], false);
        assert_eq!(s.sel.len(), 2);
        // a box crossed by the long line only, holding neither of its ends
        s.pick_box([6.0, 2.0], [5.0, 1.0], false);
        assert_eq!(s.sel, [Item::L(Line(1))]);
    }

    #[test]
    fn the_first_size_of_the_first_sketch_scales_the_drawing() {
        let drawn = |first: bool| {
            let mut s = session();
            s.first = first;
            s.tool = Tool::Rect;
            s.draw_click([-3.0, -2.0], false);
            s.draw_click([5.0, 2.0], false);
            for l in 0..2 {
                s.sel = vec![Item::L(Line(l))];
                s.apply("dimension");
            }
            // (only one size is there when the first is typed)
            let n = s.data.sk.constraints().len();
            s.data.sk.remove_constraint(n - 1);
            s.set_dimension(n - 2, "80");
            let [lo, hi] = s.extent().unwrap();
            [hi[0] - lo[0], hi[1] - lo[1]].map(|v| (v * 1e6).round() / 1e6)
        };
        assert_eq!(drawn(true), [80.0, 40.0]);
        assert_eq!(drawn(false), [80.0, 4.0]);
    }

    #[test]
    fn a_dimension_takes_a_value_a_sum_or_an_expression() {
        let mut s = session();
        s.tool = Tool::Line;
        s.draw_click([0.0, 0.0], false);
        s.draw_click([8.0, 0.0], false);
        s.sel = vec![Item::L(Line(0))];
        s.apply("dimension");
        let i = s.data.sk.constraints().len() - 1;
        let len = |s: &SketchSession| {
            let (a, b) = s.data.sk.line_points(Line(0));
            let (p, q) = (s.data.sk.point(a), s.data.sk.point(b));
            (p[0] - q[0]).hypot(p[1] - q[1])
        };
        s.set_dimension(i, "10+2,5");
        assert!((len(&s) - 12.5).abs() < 1e-9, "{}", len(&s));
        s.params.insert("w".into(), 7.0);
        s.set_dimension(i, "2*w");
        assert!((len(&s) - 14.0).abs() < 1e-9);
        assert_eq!(s.data.sk.expr(i), Some("2*w"));
        s.set_dimension(i, "2*nothing");
        assert!((len(&s) - 14.0).abs() < 1e-9);
        s.set_dimension(i, "1in");
        assert!((len(&s) - 25.4).abs() < 1e-9);
        assert_eq!(s.data.sk.expr(i), None);
    }
}
