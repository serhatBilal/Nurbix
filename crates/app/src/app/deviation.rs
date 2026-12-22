//! Inspect ▸ Deviation: a scan (a point cloud, or a mesh's points) read from a file and
//! compared with the selected body: each point's signed distance to it, coloured green within
//! the tolerance, warm outside the body and cool inside it, with the range, mean and RMS.

use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::refresh_cache;
use eframe::egui::{self, Color32, Pos2, Rect};
use nurbix_mesh::deviation::{distances_normals, summary, Summary};
use nurbix_nurbs::Vec3;

/// The deviation window and its last comparison.
pub struct DeviationState {
    pub open: bool,
    pub tol: f64,
    /// The scan's name, its points, their distances and the reference's normals nearest them
    /// (to leave out the points on the far side).
    pub name: String,
    pub points: Vec<Vec3>,
    pub dist: Vec<f64>,
    pub normals: Vec<Vec3>,
    pub summary: Option<Summary>,
}

impl Default for DeviationState {
    fn default() -> Self {
        DeviationState {
            open: false,
            tol: 0.05,
            name: String::new(),
            points: Vec::new(),
            dist: Vec::new(),
            normals: Vec::new(),
            summary: None,
        }
    }
}

/// The colour of a distance `d`: green within `tol`, yellow to red beyond it outside (to
/// `far`), cyan to blue inside.
fn colour(d: f64, tol: f64, far: f64) -> Color32 {
    if d.abs() <= tol {
        return Color32::from_rgb(70, 210, 90);
    }
    let t = ((d.abs() - tol) / (far - tol).max(1e-12)).clamp(0.0, 1.0) as f32;
    if d > 0.0 {
        Color32::from_rgb(255, (220.0 * (1.0 - t)) as u8, 40)
    } else {
        Color32::from_rgb(40, (220.0 * (1.0 - t)) as u8, 255)
    }
}

/// The surface of a body placed by `wx` as a closed mesh in world space, fine enough for `tol`.
fn reference_mesh(
    built: &crate::model::Built,
    wx: &nurbix_brep::Xform,
    tol: f64,
) -> nurbix_mesh::TriMesh {
    let mut mesh = match &built.part {
        Some(part) => {
            // the surface within a quarter of the tolerance
            let base = nurbix_brep::TessParams::for_part(part);
            let p = nurbix_brep::TessParams {
                deflection: (0.25 * tol).min(base.deflection).max(1e-4),
                ..base
            };
            nurbix_brep::tessellate_part(part, &p).0
        }
        None => (*built.mesh).clone(),
    };
    mesh.vertices = mesh.vertices.iter().map(|v| wx.point(*v)).collect();
    let size = mesh.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    mesh.weld(1e-7 * size);
    mesh
}

impl NurbixApp {
    pub(super) fn deviation_compute(&mut self) {
        self.when_built(Self::deviation_compute_built);
    }

    fn deviation_compute_built(&mut self) {
        let tol = self.deviation.tol.max(1e-6);
        refresh_cache(&self.bodies, &mut self.cache);
        let found = self.selected.and_then(|id| {
            let body = self.bodies.iter().find(|b| b.id == id)?;
            Some((id, body.world_xform(), self.cache.get(id)?.clone()))
        });
        let Some((id, wx, built)) = found else {
            self.status = tr("Deviation: select the reference body first").into();
            return;
        };
        let points = self.deviation.points.clone();
        self.run_task(tr("Deviation").into(), &[id], move || {
            let t = std::time::Instant::now();
            let reference = reference_mesh(&built, &wx, tol);
            let (d, normals) = distances_normals(&reference, &points);
            let s = summary(&d, tol);
            let took = t.elapsed();
            Box::new(move |app| app.deviation_take(tol, d, normals, s, took))
        });
    }

    fn deviation_open_scan(&mut self) {
        if self.selected.is_none() {
            self.status = tr("Deviation: select the reference body first").into();
            return;
        }
        let Some(path) = rfd::FileDialog::new()
            .add_filter(
                tr("Scan"),
                &["xyz", "asc", "txt", "pts", "pcd", "ply", "stl", "obj"],
            )
            .pick_file()
        else {
            return;
        };
        let ext = path
            .extension()
            .map(|e| e.to_string_lossy().to_ascii_lowercase())
            .unwrap_or_default();
        let points = match ext.as_str() {
            "stl" | "obj" => std::fs::read(&path)
                .map_err(|e| e.to_string())
                .and_then(|bytes| {
                    if ext == "obj" {
                        let text = String::from_utf8(bytes).map_err(|e| e.to_string())?;
                        nurbix_mesh::io::read_obj(&text).map_err(|e| e.to_string())
                    } else {
                        nurbix_mesh::io::read_stl(&bytes).map_err(|e| e.to_string())
                    }
                })
                .map(|mut m| {
                    let size = m.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
                    m.weld(1e-7 * size);
                    m.vertices
                }),
            _ => std::fs::read(&path)
                .map_err(|e| e.to_string())
                .and_then(|d| nurbix_mesh::points::read(&d, &ext))
                .map(|c| c.points),
        };
        match points {
            Ok(points) => {
                self.deviation.name = path
                    .file_name()
                    .map(|n| n.to_string_lossy().into_owned())
                    .unwrap_or_default();
                self.deviation.points = points;
                self.deviation_compute();
            }
            Err(e) => self.status = tf!("Deviation: cannot read the scan: {}", e),
        }
    }

    fn deviation_take(
        &mut self,
        tol: f64,
        d: Vec<f64>,
        normals: Vec<nurbix_nurbs::Vec3>,
        s: nurbix_mesh::deviation::Summary,
        took: std::time::Duration,
    ) {
        self.status = tf!(
            "Deviation of {} points: {} within ±{} ({}%), range {} … {}, RMS {}, in {}",
            s.count,
            s.within,
            tol,
            format!("{:.1}", 100.0 * s.within as f64 / s.count.max(1) as f64),
            format!("{:.4}", s.min),
            format!("{:.4}", s.max),
            format!("{:.4}", s.rms),
            format!("{took:.1?}")
        );
        self.deviation.dist = d;
        self.deviation.normals = normals;
        self.deviation.summary = Some(s);
    }

    pub(super) fn deviation_dialog_ui(&mut self, ctx: &egui::Context) {
        if !self.deviation.open {
            return;
        }
        let (mut open, mut again, mut close) = (false, false, false);
        let st = &mut self.deviation;
        crate::ui::task_window(tr("Deviation")).show(ctx, |ui| {
            ui.weak(tr(
                "A scan (XYZ, PCD, PLY, or a mesh's points) compared with the selected body: \
                     each point's distance to it, outside positive.",
            ));
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Tolerance ±"));
                again |= ui
                    .add(
                        egui::DragValue::new(&mut st.tol)
                            .speed(0.001)
                            .range(1e-5..=100.0)
                            .suffix(" mm"),
                    )
                    .changed();
            });
            if let Some(s) = &st.summary {
                ui.label(egui::RichText::new(&st.name).strong());
                ui.label(tf!(
                    "{} points, {} within the tolerance ({}%)",
                    s.count,
                    s.within,
                    format!("{:.1}", 100.0 * s.within as f64 / s.count.max(1) as f64)
                ));
                ui.label(tf!(
                    "Range {} … {} mm, mean {}, RMS {}",
                    format!("{:.4}", s.min),
                    format!("{:.4}", s.max),
                    format!("{:.4}", s.mean),
                    format!("{:.4}", s.rms)
                ));
                // the legend
                let far = s.min.abs().max(s.max.abs()).max(st.tol * 2.0);
                ui.horizontal_wrapped(|ui| {
                    for k in 0..=10 {
                        let d = -far + 2.0 * far * k as f64 / 10.0;
                        let (r, _) =
                            ui.allocate_exact_size(egui::vec2(18.0, 12.0), egui::Sense::hover());
                        ui.painter().rect_filled(r, 0.0, colour(d, st.tol, far));
                    }
                });
                ui.weak(tf!(
                    "−{} … +{} mm",
                    format!("{far:.3}"),
                    format!("{far:.3}")
                ));
            }
            ui.horizontal_wrapped(|ui| {
                open = ui.button(tr("Open scan…")).clicked();
                close = ui.button(tr("Close")).clicked();
            });
        });
        if open {
            self.deviation_open_scan();
        } else if again && !self.deviation.points.is_empty() {
            let tol = self.deviation.tol;
            let s = summary(&self.deviation.dist, tol);
            self.deviation.summary = Some(s);
        }
        if close {
            *self.deviation = DeviationState::default();
        }
    }

    /// The scan's points coloured by their distance, those on the side of the reference turned
    /// away from the eye left out (at most two hundred thousand drawn).
    pub(super) fn draw_deviation(&self, ui: &egui::Ui, rect: Rect) {
        let st = &self.deviation;
        let Some(s) = &st.summary else {
            return;
        };
        let painter = ui.painter_at(rect);
        let far = s.min.abs().max(s.max.abs()).max(st.tol * 2.0);
        let step = (st.points.len() / 200_000).max(1);
        let (eye, (forward, _, _)) = (self.camera.eye(), self.camera.basis());
        for ((p, d), n) in st
            .points
            .iter()
            .zip(&st.dist)
            .zip(&st.normals)
            .step_by(step)
        {
            let view = if self.camera.ortho { forward } else { *p - eye };
            if n.dot(view) > 0.0 {
                continue;
            }
            if let Some(q) = self
                .camera
                .project(*p, rect.width() as f64, rect.height() as f64)
            {
                painter.circle_filled(
                    Pos2::new(rect.left() + q[0] as f32, rect.top() + q[1] as f32),
                    2.0,
                    colour(*d, st.tol, far),
                );
            }
        }
    }
}
