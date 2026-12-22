//! View ▸ Render: the visible bodies path traced on the CPU from the current view
//! ([`nurbix_mesh::render`]), previewed in a window and saved as PNG.

use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::refresh_cache;
use eframe::egui;
use nurbix_mesh::render::{png, render, Image, Material, Object, Settings, View};
use nurbix_nurbs::Vec3;
use std::sync::mpsc::Receiver;

pub struct RenderState {
    pub open: bool,
    pub width: usize,
    pub height: usize,
    pub samples: usize,
    /// The sun's direction: azimuth and elevation (degrees).
    pub azimuth: f64,
    pub elevation: f64,
    pub sun: f64,
    pub sky: f64,
    pub floor: bool,
    pub metallic: f64,
    pub roughness: f64,
    pub exposure: f64,
    pub image: Option<Image>,
    pub texture: Option<egui::TextureHandle>,
    pub job: Option<Receiver<Option<(Image, f64)>>>,
}

impl Default for RenderState {
    fn default() -> Self {
        RenderState {
            open: false,
            width: 800,
            height: 600,
            samples: 32,
            // from the side away from the isometric view: shadows fall where they show
            azimuth: 35.0,
            elevation: 45.0,
            sun: 3.0,
            sky: 0.6,
            floor: true,
            metallic: 0.0,
            roughness: 0.45,
            exposure: 1.0,
            image: None,
            texture: None,
            job: None,
        }
    }
}

impl RenderState {
    pub(super) fn settings(&self) -> Settings {
        let (a, e) = (self.azimuth.to_radians(), self.elevation.to_radians());
        Settings {
            samples: self.samples,
            sun: Vec3::new(e.cos() * a.cos(), e.cos() * a.sin(), e.sin()),
            sun_power: self.sun,
            sky: self.sky,
            floor: self.floor.then_some(0.6),
            exposure: self.exposure,
            ..Settings::default()
        }
    }
}

impl NurbixApp {
    /// The visible bodies as render objects (world space, smooth normals, linear colours).
    fn render_objects(&mut self) -> Vec<Object> {
        refresh_cache(&self.bodies, &mut self.cache);
        let st = &self.render;
        self.bodies
            .iter()
            .filter(|b| b.visible)
            .filter_map(|b| {
                let built = self.cache.get(b.id)?;
                let wx = b.world_xform();
                let m = &built.mesh;
                let mut mesh = nurbix_mesh::TriMesh {
                    vertices: m.vertices.iter().map(|v| wx.point(*v)).collect(),
                    normals: m.normals.iter().map(|n| wx.dir(*n)).collect(),
                    triangles: m.triangles.clone(),
                };
                if mesh.normals.len() != mesh.vertices.len() {
                    mesh.normals.clear();
                }
                Some(Object {
                    mesh,
                    material: Material {
                        color: b.color.map(|c| (c as f64).max(0.0).powf(2.2)),
                        metallic: st.metallic,
                        roughness: st.roughness,
                    },
                })
            })
            .collect()
    }

    /// The camera of the view at the render's size.
    pub(super) fn render_view(&self) -> View {
        let (_, _, up) = self.camera.basis();
        View {
            eye: self.camera.eye(),
            target: self.camera.target,
            up,
            fov_y: self.camera.fov_y,
            width: self.render.width.max(16),
            height: self.render.height.max(16),
        }
    }

    /// Renders in the background.
    pub(super) fn render_start(&mut self) {
        if !self.work.inline && !self.cache.holds(&self.bodies) {
            self.when_built(Self::render_start);
            return;
        }
        if self.work.running(super::work::RENDER) {
            return;
        }
        let objects = self.render_objects();
        if objects.is_empty() {
            self.status = tr("Nothing to render").into();
            return;
        }
        let (view, settings) = (self.render_view(), self.render.settings());
        self.render.job = Some(self.work.spawn(
            super::work::RENDER,
            tr("Render").into(),
            move |_| {
                let t = std::time::Instant::now();
                let img = render(&objects, &view, &settings);
                Some((img, t.elapsed().as_secs_f64()))
            },
            || None,
        ));
        self.status.clear();
    }

    /// Renders now and writes the PNG (for the screenshot hook).
    pub(super) fn render_to(&mut self, path: &std::path::Path) {
        let objects = self.render_objects();
        let img = render(&objects, &self.render_view(), &self.render.settings());
        let _ = std::fs::write(path, png(&img));
        self.render.image = Some(img);
        self.render.texture = None;
    }

    pub(super) fn render_ui(&mut self, ctx: &egui::Context) {
        if let Some(rx) = &self.render.job {
            match rx.try_recv() {
                Ok(None) => {
                    self.render.job = None;
                    self.status = tf!(
                        "{}: internal error (see Help ▸ Report a problem)",
                        tr("Render")
                    );
                }
                Ok(Some((img, secs))) => {
                    self.render.job = None;
                    self.status = tf!(
                        "Rendered {} × {} at {} samples in {:.1} s",
                        img.width,
                        img.height,
                        self.render.samples,
                        secs
                    );
                    self.render.image = Some(img);
                    self.render.texture = None;
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => {
                    ctx.request_repaint_after(std::time::Duration::from_millis(150));
                }
                Err(_) => {
                    self.render.job = None;
                    self.status = tf!("{}: cancelled", tr("Render"));
                }
            }
        }
        if !self.render.open {
            return;
        }
        if self.render.texture.is_none() {
            if let Some(img) = &self.render.image {
                let ci = egui::ColorImage::from_rgb([img.width, img.height], &img.rgb);
                self.render.texture =
                    Some(ctx.load_texture("render", ci, egui::TextureOptions::LINEAR));
            }
        }
        let (mut go, mut save, mut close) = (false, false, false);
        let busy = self.render.job.is_some();
        let st = &mut self.render;
        crate::ui::task_window(tr("Render"))
            .floating(760.0, 560.0)
            .show(ctx, |ui| {
                ui.weak(tr(
                    "Path traced on the CPU from the current view (perspective): the bodies' \
                     colours, a sky, a sun and a floor.",
                ));
                egui::Grid::new("render").num_columns(2).show(ui, |ui| {
                    ui.label(tr("Size (px)"));
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut st.width).range(16..=4096));
                        ui.label("×");
                        ui.add(egui::DragValue::new(&mut st.height).range(16..=4096));
                    });
                    ui.end_row();
                    ui.label(tr("Samples per pixel"));
                    ui.add(egui::DragValue::new(&mut st.samples).range(1..=4096));
                    ui.end_row();
                    let row =
                        |ui: &mut egui::Ui, l: &str, v: &mut f64, s: f64, lo: f64, hi: f64| {
                            ui.label(tr(l));
                            ui.add(egui::DragValue::new(v).speed(s).range(lo..=hi));
                            ui.end_row();
                        };
                    row(ui, "Sun azimuth (°)", &mut st.azimuth, 1.0, -180.0, 180.0);
                    row(ui, "Sun elevation (°)", &mut st.elevation, 1.0, 1.0, 90.0);
                    row(ui, "Sun strength", &mut st.sun, 0.05, 0.0, 50.0);
                    row(ui, "Sky", &mut st.sky, 0.05, 0.0, 20.0);
                    row(ui, "Metallic", &mut st.metallic, 0.01, 0.0, 1.0);
                    row(ui, "Roughness", &mut st.roughness, 0.01, 0.02, 1.0);
                    row(ui, "Exposure", &mut st.exposure, 0.02, 0.05, 20.0);
                });
                ui.checkbox(&mut st.floor, tr("Floor under the model"));
                ui.horizontal(|ui| {
                    go = ui
                        .add_enabled(!busy, egui::Button::new(tr("Render")))
                        .clicked();
                    save = ui
                        .add_enabled(st.image.is_some(), egui::Button::new(tr("Save PNG…")))
                        .clicked();
                    close = ui.button(tr("Close")).clicked();
                    if busy {
                        ui.spinner();
                    }
                });
                if let Some(t) = &st.texture {
                    let size = t.size_vec2();
                    let k = (560.0 / size.x).min(1.0);
                    ui.image((t.id(), size * k));
                }
            });
        if go {
            self.render_start();
        }
        if save {
            if let Some(img) = &self.render.image {
                if let Some(path) = rfd::FileDialog::new()
                    .add_filter("PNG", &["png"])
                    .set_file_name("render.png")
                    .save_file()
                {
                    self.status = match std::fs::write(&path, png(img)) {
                        Ok(()) => tf!("Written {}", path.display()),
                        Err(e) => tf!("Save failed: {}", e),
                    };
                }
            }
        }
        if close {
            self.render.open = false;
        }
    }
}
