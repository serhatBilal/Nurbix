//! The commands most used, in a ring round the pointer (Space): which they are goes by what is
//! picked — nothing, a body, a face or an edge. Hold the key, move towards one and let go; or
//! tap it, then click. The way to a command is always the same, so the hand learns it.

use super::menus::name_and_keys;
use super::palette::Cmd;
use super::NurbixApp;
use crate::i18n::tr;
use crate::ui::icons::{self, Icon};
use eframe::egui::{self, pos2, vec2, Key, Pos2, Rect, Stroke, Vec2};

/// The ring while it is open.
pub(super) struct Halo {
    centre: Pos2,
    /// Where the pointer was: apart from the middle where the window's rim is near.
    from: Pos2,
    set: &'static [(Cmd, Icon); 8],
    /// The key that opened it, while it is still held.
    held: Option<Key>,
}

/// From the top, clockwise.
const NOTHING: [(Cmd, Icon); 8] = [
    (Cmd::FitAll, Icon::Fit),
    (Cmd::Isometric, Icon::Iso),
    (Cmd::AddBox, Icon::Box),
    (Cmd::AddCylinder, Icon::Cylinder),
    (Cmd::SketchXy, Icon::SketchXy),
    (Cmd::Section, Icon::Section),
    (Cmd::Measure, Icon::Measure),
    (Cmd::Again, Icon::Redo),
];
const BODY: [(Cmd, Icon); 8] = [
    (Cmd::Move, Icon::Move),
    (Cmd::Duplicate, Icon::Copy),
    (Cmd::Boolean, Icon::Boolean),
    (Cmd::Shell, Icon::Shell),
    (Cmd::Pattern, Icon::Pattern),
    (Cmd::Mirror, Icon::Mirror),
    (Cmd::Measure, Icon::Measure),
    (Cmd::Again, Icon::Redo),
];
const FACE: [(Cmd, Icon); 8] = [
    (Cmd::SketchBoss, Icon::Plane),
    (Cmd::Hole, Icon::Hole),
    (Cmd::MoveFace, Icon::MoveFace),
    (Cmd::DraftFaces, Icon::Draft),
    (Cmd::SketchCut, Icon::Pocket),
    (Cmd::Fillet, Icon::Fillet),
    (Cmd::Measure, Icon::Measure),
    (Cmd::DeleteFace, Icon::Cross),
];
const EDGE: [(Cmd, Icon); 8] = [
    (Cmd::Fillet, Icon::Fillet),
    (Cmd::EdgesLike, Icon::EdgePick),
    (Cmd::Chamfer, Icon::Chamfer),
    (Cmd::RoundCorner, Icon::Sphere),
    (Cmd::Thread, Icon::Thread),
    (Cmd::SurfExtend, Icon::Up),
    (Cmd::Measure, Icon::Measure),
    (Cmd::Again, Icon::Redo),
];

/// How far the commands stand from the pointer, and how far it goes before one is meant.
const REACH: Vec2 = vec2(158.0, 108.0);
const NEAR: f32 = 22.0;

/// The middle of command `k`.
fn place(centre: Pos2, k: usize) -> Pos2 {
    let a = k as f32 * std::f32::consts::FRAC_PI_4;
    centre + vec2(a.sin() * REACH.x, -a.cos() * REACH.y)
}

/// The command meant by a pointer `d` from the middle.
fn meant(d: Vec2) -> Option<usize> {
    if d.length() < NEAR {
        return None;
    }
    // (the directions of the places themselves, which stand on an ellipse)
    (0..8).max_by(|&a, &b| {
        let way = |k: usize| place(Pos2::ZERO, k).to_vec2().normalized().dot(d);
        way(a).total_cmp(&way(b))
    })
}

impl NurbixApp {
    /// Opens the ring at the pointer, when it is over the view.
    pub(super) fn open_halo(&mut self, ctx: &egui::Context) {
        let Some(p) = ctx.input(|i| i.pointer.latest_pos()) else {
            return;
        };
        let set = match (self.selected_edge, self.selected_face, self.selected) {
            (Some(_), ..) => &EDGE,
            (_, Some(_), _) => &FACE,
            (.., Some(_)) => &BODY,
            _ => &NOTHING,
        };
        // the ring stays whole at the window's rim
        let room = ctx.content_rect().shrink2(REACH + vec2(96.0, 20.0));
        let centre = if room.is_positive() { room.clamp(p) } else { p };
        let held = super::palette::cmd_keys(Cmd::Halo).map(|k| k.key);
        self.halo = Some(Halo {
            centre,
            from: p,
            set,
            held,
        });
    }

    pub(super) fn halo_ui(&mut self, ctx: &egui::Context) {
        let Some(halo) = &mut self.halo else { return };
        let (pointer, clicked, away, held) = ctx.input(|i| {
            (
                i.pointer.latest_pos(),
                i.pointer.primary_pressed(),
                i.key_pressed(Key::Escape) || i.pointer.secondary_pressed(),
                halo.held.is_some_and(|k| i.key_down(k)),
            )
        });
        // while the key is held the way the hand went counts, afterwards what it points at
        let middle = if halo.held.is_some() {
            halo.from
        } else {
            halo.centre
        };
        let at = pointer.and_then(|p| meant(p - middle));
        let let_go = halo.held.is_some() && !held;
        if let_go {
            halo.held = None;
        }
        let (centre, set) = (halo.centre, halo.set);
        // letting go on a command runs it; let go in the middle, the ring waits for a click
        let done = away || clicked || (let_go && at.is_some());
        let pal = crate::ui::palette(ctx);
        egui::Area::new(egui::Id::unique("halo"))
            .order(egui::Order::Foreground)
            .fixed_pos(centre - REACH - vec2(110.0, 30.0))
            .fade_in(false)
            .show(ctx, |ui| {
                // (what is under the ring is not clicked through it)
                ui.allocate_exact_size(
                    (REACH + vec2(110.0, 30.0)) * 2.0,
                    egui::Sense::click_and_drag(),
                );
                let paint = ui.painter();
                paint.circle(centre, 5.0, pal.panel, Stroke::new(2.0, pal.accent));
                if let Some(p) = at.map(|k| place(centre, k)) {
                    let way = (p - centre).normalized();
                    paint.line_segment(
                        [centre + way * 8.0, centre + way * 34.0],
                        Stroke::new(3.0, pal.accent),
                    );
                }
                let font = egui::FontId::proportional(13.0);
                for (k, &(c, icon)) in set.iter().enumerate() {
                    let on = at == Some(k) && self.cmd_enabled(c);
                    let color = if on {
                        egui::Color32::WHITE
                    } else if self.cmd_enabled(c) {
                        pal.text
                    } else {
                        pal.text_faint
                    };
                    let mut name = name_and_keys(c).0;
                    if c == Cmd::SketchXy {
                        name = format!("{}: {name}", tr("Sketch"));
                    }
                    let mut job =
                        egui::text::LayoutJob::simple_singleline(name, font.clone(), color);
                    job.wrap = egui::text::TextWrapping::truncate_at_width(172.0);
                    let text = paint.layout_job(job);
                    let size = vec2(text.size().x + 42.0, 30.0);
                    let r = Rect::from_center_size(place(centre, k), size);
                    paint.rect_filled(
                        r.translate(vec2(0.0, 2.0)),
                        15.0,
                        egui::Color32::from_black_alpha(40),
                    );
                    paint.rect(
                        r,
                        15.0,
                        if on { pal.accent } else { pal.panel },
                        Stroke::new(1.0, if on { pal.accent } else { pal.border }),
                        egui::StrokeKind::Inside,
                    );
                    let mark = Rect::from_center_size(
                        pos2(r.left() + 18.0, r.center().y),
                        Vec2::splat(16.0),
                    );
                    icons::paint(paint, mark, icon, color);
                    paint.galley(
                        pos2(r.left() + 31.0, r.center().y - text.size().y * 0.5),
                        text,
                        color,
                    );
                }
            });
        if done {
            self.halo = None;
            if let Some(k) = at.filter(|_| !away) {
                self.run_cmd(set[k].0);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_way_the_pointer_goes_means_the_command_there() {
        for k in 0..8 {
            assert_eq!(meant(place(Pos2::ZERO, k).to_vec2()), Some(k));
            assert_eq!(meant(place(Pos2::ZERO, k).to_vec2() * 0.4), Some(k));
        }
        assert_eq!(meant(vec2(3.0, -10.0)), None);
        assert_eq!(meant(vec2(0.0, -200.0)), Some(0));
        // no command stands on another
        for (a, b) in (0..8).flat_map(|a| (0..a).map(move |b| (a, b))) {
            let d = place(Pos2::ZERO, a) - place(Pos2::ZERO, b);
            assert!(d.x.abs() > 86.0 || d.y.abs() > 30.0, "{a} {b} {d:?}");
        }
    }

    #[test]
    fn a_command_is_in_a_ring_once() {
        for set in [&NOTHING, &BODY, &FACE, &EDGE] {
            for (i, a) in set.iter().enumerate() {
                assert!(set[..i].iter().all(|b| b.0 != a.0), "{:?}", a.0);
            }
        }
    }
}
