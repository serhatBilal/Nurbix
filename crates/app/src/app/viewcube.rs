//! On the viewport: the view cube (top right; a face, edge or corner clicked turns the view to
//! look at it, smoothly) and the floating view bar (bottom centre: fit, shading, edges, grid,
//! projection, section, measure).

use super::palette::Cmd;
use super::NurbixApp;
use crate::i18n::tr;
use crate::ui::icons::{self, Icon};
use eframe::egui::{self, pos2, Color32, Pos2, Rect, Sense, Stroke, Vec2};
use nurbix_nurbs::Vec3;

/// A turn of the view under way: from (yaw, pitch, roll) to (yaw, pitch), started at `start`
/// (seconds of the interface's clock).
#[derive(Clone, Copy, Debug)]
pub(super) struct ViewTurn {
    from: [f64; 3],
    to: [f64; 2],
    start: f64,
}

/// How long a turn takes, seconds.
const TURN: f64 = 0.35;

/// The (yaw, pitch) looking at the cube from `d` (the view's eye towards `d` from the target).
pub(super) fn view_towards(d: Vec3) -> [f64; 2] {
    let lim = 89.9f64.to_radians();
    let len = d.length().max(1e-12);
    let d = d * (1.0 / len);
    let yaw = if d.x.abs() < 1e-9 && d.y.abs() < 1e-9 {
        -std::f64::consts::FRAC_PI_2
    } else {
        d.y.atan2(d.x)
    };
    [yaw, d.z.clamp(-1.0, 1.0).asin().clamp(-lim, lim)]
}

/// `a` to `b` the short way round, at `t` (0..1).
fn turn_angle(a: f64, b: f64, t: f64) -> f64 {
    let tau = std::f64::consts::TAU;
    let mut d = (b - a) % tau;
    if d > std::f64::consts::PI {
        d -= tau;
    } else if d < -std::f64::consts::PI {
        d += tau;
    }
    a + d * t
}

impl NurbixApp {
    /// Start turning the view to (yaw, pitch).
    pub(super) fn turn_view(&mut self, to: [f64; 2], now: f64) {
        let c = &self.camera;
        self.view_turn = Some(ViewTurn {
            from: [c.yaw, c.pitch, c.roll],
            to,
            start: now,
        });
    }

    /// Move the turn under way on (the view stops turning when the user drags).
    pub(super) fn step_view_turn(&mut self, ui: &egui::Ui, dragging: bool) {
        let Some(turn) = self.view_turn else { return };
        if dragging {
            self.view_turn = None;
            return;
        }
        let now = ui.input(|i| i.time);
        let t = ((now - turn.start) / TURN).clamp(0.0, 1.0);
        let e = 1.0 - (1.0 - t).powi(3);
        self.camera.yaw = turn_angle(turn.from[0], turn.to[0], e);
        self.camera.pitch = turn.from[1] + (turn.to[1] - turn.from[1]) * e;
        self.camera.roll = turn.from[2] * (1.0 - e);
        if t >= 1.0 {
            self.view_turn = None;
        } else {
            ui.ctx().request_repaint();
        }
    }

    /// The view cube in the viewport's top right corner.
    pub(super) fn view_cube(&mut self, ui: &mut egui::Ui, rect: Rect) {
        let pal = crate::ui::palette(ui.ctx());
        let size = 96.0f32;
        let area = Rect::from_min_size(
            pos2(rect.right() - size - 14.0, rect.top() + 14.0),
            Vec2::splat(size),
        );
        let resp = ui.interact(area, ui.scope_id().with("view-cube"), Sense::click());
        let (f, r, u) = self.camera.basis();
        let back = f * -1.0;
        let centre = area.center();
        let scale = size * 0.29;
        let at =
            |p: Vec3| -> Pos2 { centre + Vec2::new(p.dot(r) as f32, -(p.dot(u) as f32)) * scale };
        let x = Vec3::new(1.0, 0.0, 0.0);
        let y = Vec3::new(0.0, 1.0, 0.0);
        let z = Vec3::new(0.0, 0.0, 1.0);
        let faces = [
            (y * -1.0, x, z, tr("Front")),
            (y, x, z, tr("Back")),
            (x, y, z, tr("Right")),
            (x * -1.0, y, z, tr("Left")),
            (z, x, y, tr("Top")),
            (z * -1.0, x, y, tr("Bottom")),
        ];
        let hover = resp.hover_pos();
        let painter = ui.painter_at(area.expand(4.0));
        // (shadow under the cube)
        painter.circle_filled(
            centre + Vec2::new(0.0, 3.0),
            size * 0.47,
            Color32::from_black_alpha(28),
        );
        let k = 0.6f64;
        let cuts = [-1.0, -k, k, 1.0];
        let mut picked: Option<Vec3> = None;
        for (n, a, b, label) in faces {
            let facing = n.dot(back);
            if facing <= 1e-3 {
                continue;
            }
            let quad = |s0: f64, s1: f64, t0: f64, t1: f64| -> [Pos2; 4] {
                [
                    at(n + a * s0 + b * t0),
                    at(n + a * s1 + b * t0),
                    at(n + a * s1 + b * t1),
                    at(n + a * s0 + b * t1),
                ]
            };
            // the face, lit by how squarely it faces the eye
            let shade = (0.55 + 0.45 * facing) as f32;
            let base = pal.surface;
            let fill = Color32::from_rgb(
                (base.r() as f32 * shade + pal.panel.r() as f32 * (1.0 - shade)) as u8,
                (base.g() as f32 * shade + pal.panel.g() as f32 * (1.0 - shade)) as u8,
                (base.b() as f32 * shade + pal.panel.b() as f32 * (1.0 - shade)) as u8,
            );
            let whole = quad(-1.0, 1.0, -1.0, 1.0);
            painter.add(egui::Shape::convex_polygon(
                whole.to_vec(),
                fill,
                Stroke::NONE,
            ));
            // the nine cells: the middle the face, the sides its edges, the corners its corners
            for i in 0..3 {
                for j in 0..3 {
                    let q = quad(cuts[i], cuts[i + 1], cuts[j], cuts[j + 1]);
                    let inside = hover.is_some_and(|p| in_quad(p, &q));
                    if inside {
                        painter.add(egui::Shape::convex_polygon(
                            q.to_vec(),
                            pal.accent_soft,
                            Stroke::new(1.0, pal.accent),
                        ));
                        let (di, dj) = (i as f64 - 1.0, j as f64 - 1.0);
                        picked = Some(n + a * di + b * dj);
                    }
                }
            }
            painter.add(egui::Shape::closed_line(
                whole.to_vec(),
                Stroke::new(1.0, pal.border),
            ));
            if facing > 0.3 {
                let alpha = ((facing - 0.3) / 0.4).clamp(0.0, 1.0) as f32;
                painter.text(
                    at(n),
                    egui::Align2::CENTER_CENTER,
                    label,
                    egui::FontId::proportional(10.5 + 1.5 * facing as f32),
                    pal.text_dim.gamma_multiply(alpha),
                );
            }
        }
        let resp = match picked {
            Some(_) => resp.on_hover_cursor(egui::CursorIcon::PointingHand),
            None => resp,
        };
        if resp.clicked() {
            if let Some(d) = picked {
                let now = ui.input(|i| i.time);
                self.turn_view(view_towards(d), now);
            }
        }
        // home (isometric) under the cube
        let home = Rect::from_min_size(
            pos2(area.left() - 4.0, area.bottom() - 22.0),
            Vec2::splat(26.0),
        );
        let mut child = ui.new_child(egui::UiBuilder::new().max_rect(home));
        if icons::button(&mut child, Icon::Iso, None, 14.0, false, true)
            .on_hover_text(tr("Isometric view"))
            .clicked()
        {
            let now = ui.input(|i| i.time);
            // (the menu's isometric view)
            self.turn_view([(-45f64).to_radians(), 30f64.to_radians()], now);
        }
    }

    /// The floating bar at the viewport's bottom centre.
    pub(super) fn view_bar(&mut self, ui: &mut egui::Ui, rect: Rect) {
        let pal = crate::ui::palette(ui.ctx());
        let groups: [&[(Cmd, Icon)]; 3] = [
            &[(Cmd::FitAll, Icon::Fit)],
            &[
                (Cmd::ShadedFaces, Icon::Shaded),
                (Cmd::Edges, Icon::Edges),
                (Cmd::Grid, Icon::Grid),
                (Cmd::Orthographic, Icon::Ortho),
            ],
            &[
                (Cmd::Section, Icon::Section),
                (Cmd::Measure, Icon::Measure),
                (Cmd::SelectFaces, Icon::Faces),
                (Cmd::SelectEdges, Icon::EdgePick),
            ],
        ];
        let icon = 17.0f32;
        let button = icon + 12.0 + 2.0;
        let count: usize = groups.iter().map(|g| g.len()).sum();
        // (with a picking mode on, the kind of face or edge to pick)
        let kinds = self.face_mode || self.edge_mode;
        let more = if kinds { 134.0 } else { 0.0 };
        let w = count as f32 * button + (groups.len() - 1) as f32 * 11.0 + 14.0 + more;
        let h = icon + 10.0 + 10.0;
        if rect.width() < w + 20.0 || rect.height() < h + 140.0 {
            return;
        }
        let bar = Rect::from_center_size(
            pos2(rect.center().x, rect.bottom() - 14.0 - h * 0.5),
            Vec2::new(w, h),
        );
        let painter = ui.painter();
        painter.rect_filled(
            bar.translate(Vec2::new(0.0, 3.0)),
            12.0,
            Color32::from_black_alpha(40),
        );
        painter.rect_filled(bar, 12.0, pal.panel.gamma_multiply(0.94));
        painter.rect_stroke(
            bar,
            12.0,
            Stroke::new(1.0, pal.border),
            egui::StrokeKind::Inside,
        );
        let mut child = ui.new_child(
            egui::UiBuilder::new()
                .max_rect(bar.shrink2(Vec2::new(7.0, 5.0)))
                .layout(egui::Layout::left_to_right(egui::Align::Center)),
        );
        child.spacing_mut().item_spacing.x = 2.0;
        for (gi, g) in groups.iter().enumerate() {
            if gi > 0 {
                child.add_space(4.0);
                let (r, _) = child.allocate_exact_size(Vec2::new(1.0, icon + 4.0), Sense::hover());
                child.painter().rect_filled(r, 0.0, pal.border);
                child.add_space(4.0);
            }
            for &(cmd, ic) in g.iter() {
                let resp = icons::button(
                    &mut child,
                    ic,
                    None,
                    icon,
                    self.cmd_on(cmd),
                    self.cmd_enabled(cmd),
                )
                .on_hover_text(super::menus::name_and_keys(cmd).0);
                if resp.clicked() {
                    self.run_cmd(cmd);
                }
            }
        }
        if kinds {
            child.add_space(6.0);
            self.kinds_ui(&mut child);
        }
    }
}

/// Whether `p` is inside the convex quad `q` (either winding).
fn in_quad(p: Pos2, q: &[Pos2; 4]) -> bool {
    let mut sign = 0.0f32;
    for k in 0..4 {
        let (a, b) = (q[k], q[(k + 1) % 4]);
        let c = (b - a).x * (p - a).y - (b - a).y * (p - a).x;
        if c.abs() < 1e-6 {
            continue;
        }
        if sign == 0.0 {
            sign = c.signum();
        } else if c.signum() != sign {
            return false;
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_cube_turns_the_view_to_face_edge_and_corner() {
        let deg = |v: [f64; 2]| [v[0].to_degrees(), v[1].to_degrees()];
        let close =
            |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).abs() < 1e-6 && (a[1] - b[1]).abs() < 1e-6;
        // the front face is the menu's front view, the right face its right view
        assert!(close(
            deg(view_towards(Vec3::new(0.0, -1.0, 0.0))),
            [-90.0, 0.0]
        ));
        assert!(close(
            deg(view_towards(Vec3::new(1.0, 0.0, 0.0))),
            [0.0, 0.0]
        ));
        // the top looks down with +y up the screen, as the menu's top view
        assert!(close(
            deg(view_towards(Vec3::new(0.0, 0.0, 1.0))),
            [-90.0, 89.9]
        ));
        // a corner looks along the cube's diagonal
        let c = deg(view_towards(Vec3::new(1.0, -1.0, 1.0)));
        assert!((c[0] + 45.0).abs() < 1e-6 && (c[1] - 35.264).abs() < 1e-3);
        // a turn goes the short way round
        let pi = std::f64::consts::PI;
        assert!((turn_angle(0.9 * pi, -0.9 * pi, 0.5) - pi).abs() < 1e-9);
        let q = [
            pos2(0.0, 0.0),
            pos2(10.0, 0.0),
            pos2(10.0, 10.0),
            pos2(0.0, 10.0),
        ];
        assert!(in_quad(pos2(5.0, 5.0), &q) && !in_quad(pos2(11.0, 5.0), &q));
    }
}
