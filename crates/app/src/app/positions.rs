//! The other positions of what moves, drawn on a sheet in dash and two dots: which mates
//! stand at another value, set in the Drawing window.

use super::drawing::Preview;
use crate::i18n::tr;
use crate::model::{Body, MateKind};
use eframe::egui;
use nurbix_mesh::drawing::{Other, Setup};

/// A mate whose value can be driven.
pub(super) struct Joint {
    of: (u64, usize),
    name: String,
    unit: &'static str,
    limits: Option<[f64; 2]>,
    /// Where it stands.
    at: f64,
}

/// The mates of `bodies` that can be driven, those that follow another one left out.
pub(super) fn joints(bodies: &[Body]) -> Vec<Joint> {
    let of = |b: &Body| -> Vec<Joint> {
        let all = b.mates.iter().enumerate();
        all.filter(|(_, m)| m.kind.drivable() && m.follow.is_none())
            .map(|(k, m)| Joint {
                of: (b.id, k),
                name: crate::mechanism::joint_name(bodies, b, k),
                unit: match m.kind {
                    MateKind::Slider => " mm",
                    _ => "°",
                },
                limits: m.limits.map(|[a, b]| [a.min(b), a.max(b)]),
                at: m.held_gap(),
            })
            .collect()
    };
    bodies.iter().flat_map(of).collect()
}

impl Joint {
    /// Where it might be drawn next: at the limit farther from where it stands, else a good
    /// way on.
    fn elsewhere(&self) -> f64 {
        match (self.limits, self.unit) {
            (Some([a, b]), _) if (self.at - a).abs() > (self.at - b).abs() => a,
            (Some([_, b]), _) => b,
            (None, "°") => self.at + 45.0,
            (None, _) => self.at + 20.0,
        }
    }
}

/// The other positions on the sheet `setup`.
pub(super) fn positions_ui(ui: &mut egui::Ui, setup: &mut Setup, joints: &[Joint], p: &Preview) {
    if joints.is_empty() && setup.others.is_empty() {
        return;
    }
    if !crate::ui::section(ui, tr("Other positions")) {
        return;
    }
    let stuck = p.views.as_ref().map_or(&[][..], |(_, ann)| &ann.stuck);
    let mut gone = None;
    for (i, o) in setup.others.iter_mut().enumerate() {
        let joint = joints.iter().find(|j| j.of == (o.body, o.mate));
        ui.horizontal(|ui| {
            egui::ComboBox::from_id_salt(("other-position", i))
                .selected_text(joint.map_or(tr("the mate is gone"), |j| &j.name))
                .width(150.0)
                .truncate()
                .show_ui(ui, |ui| {
                    for j in joints {
                        let on = j.of == (o.body, o.mate);
                        if ui.selectable_label(on, &j.name).clicked() && !on {
                            (o.body, o.mate) = j.of;
                            o.value = j.elsewhere();
                        }
                    }
                });
            let [lo, hi] = joint.and_then(|j| j.limits).unwrap_or([-1e6, 1e6]);
            let value = egui::DragValue::new(&mut o.value)
                .speed(0.5)
                .range(lo..=hi)
                .max_decimals(3)
                .suffix(joint.map_or("", |j| j.unit));
            ui.add_enabled(joint.is_some(), value);
            if ui
                .small_button("×")
                .on_hover_text(tr("take this position off"))
                .clicked()
            {
                gone = Some(i);
            }
        });
        if stuck.contains(&i) {
            ui.colored_label(
                ui.visuals().warn_fg_color,
                tr("The mates do not let it get there"),
            );
        }
    }
    if let Some(i) = gone {
        setup.others.remove(i);
    }
    if let Some(j) = joints.first() {
        if ui
            .button(tr("+ Other position"))
            .on_hover_text(tr(
                "Draws what moves a second time, in thin dash and two dots, where it stands with a mate at another value: the far end of a stroke, an open lid.",
            ))
            .clicked()
        {
            let j = (joints.iter())
                .find(|j| !setup.others.iter().any(|o| (o.body, o.mate) == j.of))
                .unwrap_or(j);
            setup.others.push(Other {
                body: j.of.0,
                mate: j.of.1,
                value: j.elsewhere(),
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::drawing::{drawing_views_of, sheet_of};
    use crate::model::{hinge_mated, refresh_cache, BuiltCache, Geometry};
    use nurbix_mesh::drawing::{to_dxf, to_svg, Drawing, Kind, View};
    use nurbix_nurbs::Vec3;

    /// A block of 80 × 50 × 30 with a lid 4 thick on it, hinged along its back edge.
    fn box_and_lid() -> Vec<Body> {
        let cube = |id: u64, sz: f64| {
            let (sx, sy) = (80.0, 50.0);
            crate::holding::body(id, Geometry::Box { sx, sy, sz })
        };
        let (base, mut lid) = (cube(1, 30.0), cube(2, 4.0));
        lid.pos = [0.0, 0.0, 30.0];
        let axis = (Vec3::new(0.0, 50.0, 30.0), Vec3::new(1.0, 0.0, 0.0));
        let lid = hinge_mated(&lid, axis, &base, axis);
        vec![base, lid]
    }

    #[test]
    fn what_moves_is_drawn_again_where_a_mate_takes_it() {
        let mut bodies = box_and_lid();
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let all = joints(&bodies);
        assert_eq!((all.len(), all[0].of, all[0].unit), (1, (2, 0), "°"));
        let shut = all[0].at;
        let mut drawing = Drawing::default();
        let mut made = |bodies: &[Body], turn: f64| {
            drawing.sheets[0].others = vec![Other {
                body: 2,
                mate: 0,
                value: shut + turn,
            }];
            let (views, ann) = drawing_views_of(bodies, &cache, &drawing, 0).unwrap();
            let sheet = sheet_of(&views, &ann, &drawing, 0, "t", &[], &[]);
            (views, ann, sheet)
        };
        let of = |views: &[View], name: &str| -> View {
            views.iter().find(|v| v.name == name).cloned().unwrap()
        };
        // which way is up is the axis' to say: one quarter turn opens it, the other folds it
        // down behind the block
        let high = |turn: f64, made: &mut dyn FnMut(&[Body], f64) -> Vec<View>| {
            let v = of(&made(&bodies, turn), "Left");
            v.ghost.bounds().unwrap().1[1]
        };
        let mut views_at = |b: &[Body], t: f64| made(b, t).0;
        let up = if high(90.0, &mut views_at) > 60.0 {
            90.0
        } else {
            -90.0
        };
        let (views, ann, sheet) = made(&bodies, up);
        assert!(ann.stuck.is_empty());
        for (name, size, lo, hi) in [
            // (the view of it as it is, and the lid standing on the back edge)
            ("Front", [80.0, 34.0], 30.0, 80.0),
            ("Left", [50.0, 34.0], 30.0, 80.0),
        ] {
            let v = of(&views, name);
            assert!(
                (0..2).all(|k| (v.max[k] - v.min[k] - size[k]).abs() < 1e-6),
                "{name}"
            );
            let (a, b) = v.ghost.bounds().unwrap();
            assert!(b[1] <= hi + 1e-6 && b[1] > hi - 1e-6, "{name} {b:?}");
            // (what the lid's far side hides of itself is left out, the block never drawn)
            assert!(a[1] >= lo - 1e-6, "{name} {a:?}");
            assert!(v.ghost.lines.iter().all(|l| l.kind == Kind::Phantom));
            assert!(v.lines.iter().all(|l| l.kind != Kind::Phantom));
        }
        // on the paper: in dash and two dots, inside the border, no view over another's
        let phantom: Vec<_> = sheet
            .lines
            .iter()
            .filter(|l| l.kind == Kind::Phantom)
            .collect();
        assert!(phantom.len() > 8);
        let (w, h) = (sheet.width, sheet.height);
        let inside = |p: [f64; 2]| p[0] > 10.0 && p[0] < w - 10.0 && p[1] > 10.0 && p[1] < h - 10.0;
        assert!(phantom.iter().all(|l| inside(l.a) && inside(l.b)));
        assert!(to_svg(&sheet).contains("6 1 0.6 1 0.6 1"));
        let dxf = to_dxf(&sheet);
        assert!(dxf.contains("LINE\n8\nPHANTOM\n") && dxf.contains("73\n6\n40\n10.2\n"));
        // folded down it is seen under the block alone, and the sizes go under it
        let (views, _, sheet) = made(&bodies, -up);
        let v = of(&views, "Front");
        let (a, b) = v.ghost.bounds().unwrap();
        assert!((a[1] + 20.0).abs() < 1e-6 && b[1] < 1e-6, "{a:?} {b:?}");
        let f = sheet.frames.iter().find(|f| f.name == "Front").unwrap();
        let wide = sheet.texts.iter().find(|t| t.text == "80").unwrap();
        assert!(
            wide.at[1] < f.min[1] - 20.0 * sheet.scale - 3.0,
            "{wide:?} {f:?}"
        );
        // held within its limits it does not get there, and that is told; so with a mate that
        // is not there
        bodies[1].mates[0].limits = Some([shut - 30.0, shut + 30.0]);
        let (views, ann, _) = made(&bodies, up);
        assert_eq!(ann.stuck, [0]);
        assert!(views.iter().all(|v| v.ghost.bounds().is_none()));
        bodies[1].mates.clear();
        assert_eq!(made(&bodies, up).1.stuck, [0]);
        assert!(joints(&bodies).is_empty());
    }
}
