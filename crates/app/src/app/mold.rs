//! Modify ▸ Mold: the selected body's mold halves for a pull direction and a flat parting
//! plane ([`nurbix_brep::mold`]), its undercuts, and the parting line drawn on the view.

use super::NurbixApp;
use crate::derived::{Make, Source};
use crate::i18n::{tf, tr};
use crate::model::{refresh_cache, Geometry};
use eframe::egui;
use nurbix_nurbs::Vec3;

/// The pull directions offered.
const AXES: [(&str, [f64; 3]); 6] = [
    ("+Z", [0.0, 0.0, 1.0]),
    ("-Z", [0.0, 0.0, -1.0]),
    ("+Y", [0.0, 1.0, 0.0]),
    ("-Y", [0.0, -1.0, 0.0]),
    ("+X", [1.0, 0.0, 0.0]),
    ("-X", [-1.0, 0.0, 0.0]),
];

#[derive(Default)]
pub struct MoldState {
    pub open: bool,
    pub body: Option<u64>,
    pub axis: usize,
    /// The parting plane's height along the pull.
    pub at: f64,
    pub margin: f64,
    /// The quick undercut count at this plane (before the halves are made).
    pub undercuts: Option<usize>,
}

impl NurbixApp {
    fn mold_part(&self, id: u64) -> Option<nurbix_brep::Part> {
        let b = self.bodies.iter().find(|b| b.id == id)?;
        Some(self.part_of(id)?.transformed(&b.world_xform()))
    }

    fn pull(&self) -> Vec3 {
        let a = AXES[self.mold.axis.min(5)].1;
        Vec3::new(a[0], a[1], a[2])
    }

    /// The selected body's highest point along the pull (the default parting plane: a cup
    /// open towards the pull parts at its rim).
    fn mold_top(&mut self, id: u64) -> f64 {
        refresh_cache(&self.bodies, &mut self.cache);
        let pull = self.pull();
        let (Some(b), Some(built)) = (self.bodies.iter().find(|b| b.id == id), self.cache.get(id))
        else {
            return 0.0;
        };
        let wx = b.world_xform();
        built
            .mesh
            .vertices
            .iter()
            .map(|v| wx.point(*v).dot(pull))
            .fold(f64::MIN, f64::max)
    }

    pub(super) fn open_mold(&mut self) {
        let Some(id) = self.selected else {
            self.status = tr("Select a solid body first").into();
            return;
        };
        self.mold.body = Some(id);
        self.mold.at = self.mold_top(id);
        if self.mold.margin <= 0.0 {
            self.mold.margin = 10.0;
        }
        self.mold.undercuts = None;
        self.mold.open = true;
    }

    /// The mold halves of the body as two new bodies.
    pub(super) fn make_mold(&mut self) {
        let Some(id) = self.mold.body else { return };
        let Some(part) = self.mold_part(id) else {
            self.status = tr("The body has no B-Rep faces").into();
            return;
        };
        let (pull, at, margin) = (self.pull(), self.mold.at, self.mold.margin);
        self.run_task(tr("Mold").into(), &[id], move || {
            let t = std::time::Instant::now();
            let made = nurbix_brep::mold::mold(&part, pull, at, margin).map_err(|e| e.to_string());
            let secs = t.elapsed().as_secs_f64();
            // parted at its top, it stays so as the part grows
            let top = crate::derived::top_along(&part, pull);
            let at = ((at - top).abs() > 1e-6 * top.abs().max(1.0)).then_some(at);
            let plan = (id, [pull.x, pull.y, pull.z], at, margin);
            Box::new(move |app| app.mold_take(made, plan, secs))
        });
    }

    /// Adds the halves made, as bodies that follow the part (`plan`: its number, the pull, the
    /// parting plane's height, the margin).
    fn mold_take(
        &mut self,
        made: Result<nurbix_brep::mold::Mold, String>,
        plan: (u64, [f64; 3], Option<f64>, f64),
        secs: f64,
    ) {
        let (id, pull, at, margin) = plan;
        match made {
            Ok(m) => {
                let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
                    return;
                };
                let source = Source::new(b, nurbix_brep::Xform::IDENTITY);
                let before = self.bodies.clone();
                for (core, name, color) in [
                    (false, "Cavity", [0.55, 0.7, 0.95]),
                    (true, "Core", [0.95, 0.7, 0.45]),
                ] {
                    let half = Geometry::Linked {
                        from: vec![source.clone()],
                        make: Make::Mold {
                            pull,
                            at,
                            margin,
                            core,
                        },
                    };
                    let nid = self.add(half, [0.0; 3]);
                    if let Some(b) = self.bodies.iter_mut().find(|b| b.id == nid) {
                        b.name = tr(name).to_string();
                        b.color = color;
                    }
                }
                self.push_undo(before);
                self.upload_pending = true;
                self.mold.undercuts = Some(m.undercuts.len());
                self.status = tf!(
                    "Mold made in {:.1} s: {} undercut faces, {} cores moved across",
                    secs,
                    m.undercuts.len(),
                    m.moved
                );
            }
            Err(e) => self.status = tf!("Mold failed: {}", e),
        }
    }

    pub(super) fn mold_dialog_ui(&mut self, ctx: &egui::Context) {
        if !self.mold.open {
            return;
        }
        let (mut make, mut check, mut close, mut axis_changed) = (false, false, false, false);
        let st = &mut self.mold;
        crate::ui::task_window(tr("Mold")).show(ctx, |ui| {
            ui.weak(tr(
                "A block round the body less the body, split by a flat parting plane square \
                     to the pull: the cavity goes with the pull, the core against it.",
            ));
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Pull"));
                for (i, (name, _)) in AXES.iter().enumerate() {
                    if ui.radio_value(&mut st.axis, i, *name).changed() {
                        axis_changed = true;
                    }
                }
            });
            egui::Grid::new("mold").num_columns(2).show(ui, |ui| {
                ui.label(tr("Parting plane at"));
                if ui.add(crate::units::len(&mut st.at).speed(0.1)).changed() {
                    st.undercuts = None;
                }
                ui.end_row();
                ui.label(tr("Block margin"));
                ui.add(
                    crate::units::len(&mut st.margin)
                        .speed(0.1)
                        .range(0.1..=1e4),
                );
                ui.end_row();
            });
            if let Some(n) = st.undercuts {
                if n == 0 {
                    ui.label(tr("No undercuts."));
                } else {
                    ui.colored_label(
                        egui::Color32::LIGHT_RED,
                        tf!("{} faces face the wrong way for their half (undercuts)", n),
                    );
                }
            }
            ui.horizontal_wrapped(|ui| {
                check = ui.button(tr("Check undercuts")).clicked();
                make = ui.button(tr("Make mold")).clicked();
                close = ui.button(tr("Close")).clicked();
            });
        });
        if axis_changed {
            if let Some(id) = self.mold.body {
                self.mold.at = self.mold_top(id);
            }
            self.mold.undercuts = None;
        }
        if check {
            if let Some(part) = self.mold.body.and_then(|id| self.mold_part(id)) {
                let n = nurbix_brep::mold::undercuts(&part, self.pull(), self.mold.at, 1e-3).len();
                self.mold.undercuts = Some(n);
            }
        }
        if make {
            self.when_built(Self::make_mold);
        }
        if close {
            self.mold.open = false;
        }
    }

    /// The parting line: the body's section by the parting plane, in red.
    pub(super) fn draw_parting_line(&self, ui: &egui::Ui, rect: egui::Rect) {
        if !self.mold.open {
            return;
        }
        let Some(id) = self.mold.body else { return };
        let (Some(b), Some(built)) = (self.bodies.iter().find(|b| b.id == id), self.cache.get(id))
        else {
            return;
        };
        let wx = b.world_xform();
        let pull = self.pull();
        let loops = built
            .mesh
            .section_loops(pull, self.mold.at, |v| wx.point(v));
        let painter = ui.painter_at(rect);
        for l in loops {
            let pts: Vec<egui::Pos2> = l
                .iter()
                .filter_map(|p| {
                    self.camera
                        .project(*p, rect.width() as f64, rect.height() as f64)
                        .map(|q| {
                            egui::Pos2::new(rect.left() + q[0] as f32, rect.top() + q[1] as f32)
                        })
                })
                .collect();
            painter.add(egui::Shape::line(
                pts,
                egui::Stroke::new(2.5, egui::Color32::from_rgb(255, 70, 60)),
            ));
        }
    }
}
