//! View ▸ Render: the visible bodies path traced on the CPU from the current view
//! ([`nurbix_mesh::render`]) in the light chosen ([`crate::studio`]). The picture is shown from
//! its first pass on, follows what is changed, and is saved as PNG or JPEG.

use super::NurbixApp;
use crate::i18n::{tf, tr, tr_said};
use crate::model::refresh_cache;
use crate::studio::{picture_file, Behind, Ground, Light, Setup, MOST};
use crate::ui;
use eframe::egui::{self, vec2, Color32, Rect, Sense, Stroke};
use nurbix_mesh::light::Studio;
use nurbix_mesh::render::{png, render, Image, Object, Tracer, View};
use std::sync::mpsc::Receiver;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// The picture as far as it is.
#[derive(Default)]
struct Shown {
    image: Option<Arc<Image>>,
    done: usize,
}

/// A picture being made.
struct Job {
    rx: Receiver<Result<f64, String>>,
    shown: Arc<Mutex<Shown>>,
    of: Setup,
    view: View,
    stamp: u64,
}

#[derive(Default)]
pub struct RenderState {
    pub open: bool,
    /// Once asked for, the picture is made anew when something of it changes.
    held: bool,
    job: Option<Job>,
    /// The picture there is, how many paths it has, and what it was made from.
    pub image: Option<Arc<Image>>,
    done: usize,
    of: Option<(Setup, View, u64)>,
    texture: Option<egui::TextureHandle>,
    objects: Option<(u64, Arc<Vec<Object>>)>,
    lights: Option<egui::TextureHandle>,
    said: Option<String>,
    /// [`crate::doc::Settings::render`] as the last undo step left it.
    pub rest: Option<Setup>,
}

/// Pictures of the program's own lights, side by side (see `tests::lights`).
const LIGHTS: &[u8] = include_bytes!("../../../../assets/lights.jpg");

enum Ask {
    Go,
    Stop,
    Save,
    Copy,
    Map,
    Close,
    /// What is at a place of the picture (0 to 1 each way) is to be sharp.
    Sharp([f32; 2]),
}

impl NurbixApp {
    /// How the picture is made.
    pub(super) fn render_setup(&self) -> Setup {
        self.settings.render.clone().unwrap_or_default()
    }

    /// What the bodies shown look like and where they are, in one number.
    fn render_stamp(&self, setup: &Setup) -> u64 {
        use std::hash::{Hash, Hasher};
        let mut h = std::collections::hash_map::DefaultHasher::new();
        for b in self.shown_bodies().iter().filter(|b| b.visible) {
            (b.id, super::work::stamp(b)).hash(&mut h);
            b.color.map(f32::to_bits).hash(&mut h);
            (Arc::as_ptr(&b.looks) as usize).hash(&mut h);
        }
        [setup.metallic, setup.roughness]
            .map(f64::to_bits)
            .hash(&mut h);
        h.finish()
    }

    /// The visible bodies as render objects (world space, smooth normals, linear colours).
    fn render_objects(&mut self, setup: &Setup) -> Arc<Vec<Object>> {
        refresh_cache(&self.bodies, &mut self.cache);
        let stamp = self.render_stamp(setup);
        if let Some((of, o)) = &self.render.objects {
            if *of == stamp {
                return o.clone();
            }
        }
        let all = crate::look::objects(&self.shown_bodies(), &self.cache, &setup.plain());
        let all = Arc::new(all.into_iter().map(|(_, o)| o).collect::<Vec<_>>());
        self.render.objects = Some((stamp, all.clone()));
        all
    }

    /// The camera of the view at the render's size.
    pub(super) fn render_view(&self, [width, height]: [usize; 2]) -> View {
        let (_, _, up) = self.camera.basis();
        View {
            eye: self.camera.eye(),
            target: self.camera.target,
            up,
            fov_y: self.camera.fov_y,
            width,
            height,
        }
    }

    /// Renders in the background, pass by pass.
    pub(super) fn render_start(&mut self) {
        if !self.work.inline && !self.cache.holds(&self.bodies) {
            self.when_built(Self::render_start);
            return;
        }
        if self.work.running(super::work::RENDER) {
            return;
        }
        let setup = self.render_setup().sound();
        let objects = self.render_objects(&setup);
        if objects.is_empty() {
            self.status = tr("Nothing to render").into();
            self.render.held = false;
            return;
        }
        let view = self.render_view(setup.size);
        let shown = Arc::new(Mutex::new(Shown::default()));
        let (to, of) = (shown.clone(), setup.clone());
        let rx = self.work.spawn(
            super::work::RENDER,
            tr("Render").into(),
            move |p| {
                use std::sync::atomic::Ordering::Relaxed;
                let t = Instant::now();
                let settings = of.settings(&view)?;
                let mut tracer = Tracer::new(&objects, &view, &settings);
                let all = of.samples;
                p.total.store(all, Relaxed);
                let mut seen = Instant::now();
                while tracer.done() < all {
                    // (each pass as large as all before it, but none too long to wait for)
                    let n = tracer.done().clamp(1, 32).min(all - tracer.done());
                    tracer.pass(n);
                    let done = tracer.done();
                    p.done.store(done, Relaxed);
                    let show = done == all || done <= 2 || seen.elapsed().as_secs_f64() > 1.0;
                    if show {
                        let image = Arc::new(tracer.picture(of.clean));
                        let image = Some(image);
                        *to.lock().unwrap_or_else(|e| e.into_inner()) = Shown { image, done };
                        seen = Instant::now();
                    }
                }
                Ok(t.elapsed().as_secs_f64())
            },
            || Err("internal".into()),
        );
        let stamp = self.render.objects.as_ref().map_or(0, |(s, _)| *s);
        self.render.held = true;
        self.render.said = None;
        self.render.job = Some(Job {
            rx,
            shown,
            of: setup,
            view,
            stamp,
        });
        self.status.clear();
    }

    /// Renders now and writes the PNG (for the screenshot hook).
    pub(super) fn render_to(&mut self, path: &std::path::Path) {
        let setup = self.render_setup().sound();
        let objects = self.render_objects(&setup);
        let view = self.render_view(setup.size);
        let Ok(settings) = setup.settings(&view) else {
            return;
        };
        let img = render(&objects, &view, &settings);
        let _ = std::fs::write(path, png(&img));
        self.render.image = Some(Arc::new(img));
        self.render.texture = None;
        self.render.done = setup.samples;
        let stamp = self.render.objects.as_ref().map_or(0, |(s, _)| *s);
        self.render.of = Some((setup, view, stamp));
    }

    /// Takes what the work has so far.
    fn render_take(&mut self, ctx: &egui::Context) {
        let Some(job) = &self.render.job else { return };
        let now = std::mem::take(&mut *job.shown.lock().unwrap_or_else(|e| e.into_inner()));
        let came = job.rx.try_recv();
        if let Some(img) = now.image {
            self.render.image = Some(img);
            self.render.done = now.done;
            self.render.texture = None;
            self.render.of = Some((job.of.clone(), job.view, job.stamp));
        }
        match came {
            Ok(Ok(secs)) => {
                if let Some(img) = &self.render.image {
                    self.status = tf!(
                        "Rendered {} × {} at {} samples in {:.1} s",
                        img.width,
                        img.height,
                        self.render.done,
                        secs
                    );
                }
                self.render.job = None;
            }
            Ok(Err(e)) => {
                self.render.job = None;
                self.render.held = false;
                self.render.said = Some(match e.as_str() {
                    "internal" => tf!(
                        "{}: internal error (see Help ▸ Report a problem)",
                        tr("Render")
                    ),
                    e => tr_said(e),
                });
            }
            Err(std::sync::mpsc::TryRecvError::Empty) => {
                ctx.request_repaint_after(Duration::from_millis(100));
            }
            Err(_) => self.render.job = None,
        }
    }

    /// Begins again when what the picture is made of has changed.
    fn render_follow(&mut self, ctx: &egui::Context) {
        if !self.render.held || !self.cache.holds(&self.bodies) {
            return;
        }
        let setup = self.render_setup().sound();
        let view = self.render_view(setup.size);
        let now = self.render.job.as_ref().map(|j| (&j.of, &j.view, j.stamp));
        let was = self.render.of.as_ref().map(|(s, v, n)| (s, v, *n));
        if now.or(was) == Some((&setup, &view, self.render_stamp(&setup))) {
            return;
        }
        if self.render.job.is_some() {
            // (but something of each is seen while a value is dragged)
            let begun = self.render.of.as_ref().map(|(s, v, n)| (s, v, *n)) == now;
            if begun || now.is_some_and(|(s, _, _)| s.size != setup.size) {
                self.work.stop(super::work::RENDER);
                self.render.job = None;
            }
            ctx.request_repaint_after(Duration::from_millis(30));
        } else if self.work.running(super::work::RENDER) {
            ctx.request_repaint_after(Duration::from_millis(30));
        } else {
            self.render_start();
        }
    }

    pub(super) fn render_ui(&mut self, ctx: &egui::Context) {
        self.render_take(ctx);
        if !self.render.open {
            return;
        }
        self.render_follow(ctx);
        if self.render.texture.is_none() {
            if let Some(img) = &self.render.image {
                let size = [img.width, img.height];
                let ci = match img.alpha.len() == img.width * img.height {
                    false => egui::ColorImage::from_rgb(size, &img.rgb),
                    true => {
                        let points = img.rgb.chunks(3).zip(&img.alpha);
                        let all: Vec<u8> =
                            points.flat_map(|(c, a)| [c[0], c[1], c[2], *a]).collect();
                        egui::ColorImage::from_rgba_unmultiplied(size, &all)
                    }
                };
                let t = ctx.load_texture("render", ci, egui::TextureOptions::LINEAR);
                self.render.texture = Some(t);
            }
        }
        if self.render.lights.is_none() {
            if let Ok(img) = image::load_from_memory(LIGHTS) {
                let img = img.to_rgb8();
                let size = [img.width() as usize, img.height() as usize];
                let ci = egui::ColorImage::from_rgb(size, img.as_raw());
                let t = ctx.load_texture("lights", ci, egui::TextureOptions::LINEAR);
                self.render.lights = Some(t);
            }
        }
        let was = self.render_setup();
        let mut s = was.clone();
        let mut ask = None;
        let busy = self.render.job.is_some();
        let st = &self.render;
        ui::task_window(tr("Render"))
            .floating(1080.0, 690.0)
            .show(ctx, |ui| {
                let high = (ctx.content_rect().height() - 190.0).clamp(260.0, 640.0);
                let wide = ui.available_width();
                let row = egui::Layout::left_to_right(egui::Align::Min);
                ui.allocate_ui_with_layout(vec2(wide, high), row, |ui| {
                    ui.set_max_height(high);
                    let column = |ui: &mut egui::Ui, w: f32, add: &mut dyn FnMut(&mut egui::Ui)| {
                        let down = egui::Layout::top_down(egui::Align::Min);
                        ui.allocate_ui_with_layout(vec2(w, high), down, |ui| {
                            ui.set_min_size(vec2(w, high));
                            ui.set_max_width(w);
                            add(ui);
                        });
                    };
                    let left = 300.0;
                    let rest = wide - left - 2.0 * ui.spacing().item_spacing.x - 6.0;
                    column(ui, left, &mut |ui| {
                        egui::ScrollArea::vertical()
                            .id_salt("render-how")
                            .auto_shrink(false)
                            .show(ui, |ui| {
                                ui.set_max_width(left - 14.0);
                                light_ui(ui, &mut s, st.lights.as_ref(), &mut ask);
                                ground_ui(ui, &mut s);
                                camera_ui(ui, &mut s);
                                picture_ui(ui, &mut s);
                            });
                    });
                    ui.separator();
                    column(ui, rest, &mut |ui| canvas(ui, st, &s, high, &mut ask));
                });
                ui.separator();
                ui.horizontal(|ui| {
                    if busy {
                        if ui.button(tr("Stop rendering")).clicked() {
                            ask = Some(Ask::Stop);
                        }
                    } else if ui.button(tr("Render")).clicked() {
                        ask = Some(Ask::Go);
                    }
                    let there = st.image.is_some();
                    for (name, a) in [
                        (tr("Save picture…"), Ask::Save),
                        (tr("Copy picture"), Ask::Copy),
                    ] {
                        if ui.add_enabled(there, egui::Button::new(name)).clicked() {
                            ask = Some(a);
                        }
                    }
                    if ui.button(tr("Close")).clicked() {
                        ask = Some(Ask::Close);
                    }
                    if busy {
                        ui.spinner();
                    }
                    if let Some(e) = &st.said {
                        ui.colored_label(ui::palette(ui.ctx()).danger, e);
                    } else if let Some(img) = &st.image {
                        let all = st.of.as_ref().map_or(st.done, |(s, _, _)| s.samples);
                        ui.weak(tf!(
                            "{} × {}, {} of {} paths",
                            img.width,
                            img.height,
                            st.done,
                            all
                        ));
                    }
                });
            });
        if s != was {
            self.settings.render = Some(s);
            self.dirty = true;
        }
        if let Some(a) = ask {
            self.render_do(ctx, a);
        }
    }

    fn render_do(&mut self, ctx: &egui::Context, a: Ask) {
        match a {
            Ask::Go => self.render_start(),
            Ask::Stop => {
                self.work.stop(super::work::RENDER);
                self.render.job = None;
                self.render.held = false;
            }
            Ask::Close => {
                self.render.open = false;
                self.render_do(ctx, Ask::Stop);
            }
            Ask::Map => {
                let file = rfd::FileDialog::new()
                    .add_filter("HDR, PNG, JPEG", &["hdr", "pic", "png", "jpg", "jpeg"])
                    .pick_file();
                if let Some(f) = file {
                    let mut s = self.render_setup();
                    s.lit_by(f);
                    self.settings.render = Some(s);
                    self.dirty = true;
                }
            }
            Ask::Copy => {
                if let Some(img) = &self.render.image {
                    let size = [img.width, img.height];
                    ctx.copy_image(egui::ColorImage::from_rgb(size, &img.rgb));
                    self.status = tr("The picture is on the clipboard").into();
                }
            }
            Ask::Save => {
                let Some(img) = self.render.image.clone() else {
                    return;
                };
                let Some(path) = rfd::FileDialog::new()
                    .add_filter("PNG", &["png"])
                    .add_filter("JPEG", &["jpg", "jpeg"])
                    .set_file_name("render.png")
                    .save_file()
                else {
                    return;
                };
                let out = picture_file(&img, &path)
                    .map_err(|e| tr_said(&e))
                    .and_then(|b| std::fs::write(&path, b).map_err(|e| e.to_string()));
                self.status = match out {
                    Ok(()) => tf!("Written {}", path.display()),
                    Err(e) => tf!("Save failed: {}", e),
                };
            }
            Ask::Sharp([x, y]) => {
                let Some((_, view, _)) = &self.render.of else {
                    return;
                };
                let d = view.ray([x, y].map(f64::from));
                let at = crate::model::pick_hit(&self.shown_bodies(), &self.cache, view.eye, d);
                let mut s = self.render_setup();
                match at {
                    Some((_, p)) => s.focus = Some([p.x, p.y, p.z]),
                    None => return,
                }
                if s.blur == 0.0 {
                    s.blur = 0.3;
                }
                self.settings.render = Some(s);
                self.dirty = true;
            }
        }
    }
}

/// A value on a slider.
fn slide(
    ui: &mut egui::Ui,
    name: &str,
    v: &mut f64,
    range: std::ops::RangeInclusive<f64>,
    digits: usize,
) -> egui::Response {
    ui::named(ui, tr(name));
    let r = ui.add(egui::Slider::new(v, range).fixed_decimals(digits));
    ui.end_row();
    r
}

fn light_ui(
    ui: &mut egui::Ui,
    s: &mut Setup,
    pictures: Option<&egui::TextureHandle>,
    ask: &mut Option<Ask>,
) {
    if !ui::section(ui, tr("Lighting")) {
        return;
    }
    let pal = ui::palette(ui.ctx());
    let n = Studio::ALL.len() as f32;
    let size = vec2((ui.available_width() - 12.0) / 3.0, 64.0);
    for (r, three) in Studio::ALL.chunks(3).enumerate() {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 6.0;
            for (k, of) in three.iter().enumerate() {
                let (rect, resp) = ui.allocate_exact_size(size, Sense::click());
                let on = s.light == Light::Of(*of);
                if let Some(t) = pictures {
                    let i = (3 * r + k) as f32;
                    let uv =
                        Rect::from_min_max(egui::pos2(i / n, 0.0), egui::pos2((i + 1.0) / n, 1.0));
                    egui::Image::new((t.id(), rect.size()))
                        .uv(uv)
                        .corner_radius(6.0)
                        .paint_at(ui, rect);
                }
                let line = match (on, resp.hovered()) {
                    (true, _) => Stroke::new(2.0, pal.accent),
                    (_, true) => Stroke::new(1.0, pal.text_dim),
                    _ => Stroke::new(1.0, pal.border),
                };
                ui.painter()
                    .rect_stroke(rect, 6.0, line, egui::StrokeKind::Inside);
                if resp.on_hover_text(tr(of.name())).clicked() {
                    s.lit(*of);
                }
            }
        });
    }
    ui.horizontal(|ui| {
        let hint = "a picture of light from every direction (HDRI): a Radiance .hdr file, or a PNG or JPEG";
        if ui
            .button(tr("Light from a picture…"))
            .on_hover_text(tr(hint))
            .clicked()
        {
            *ask = Some(Ask::Map);
        }
    });
    match &s.light {
        Light::Of(of) => ui.weak(tr(of.name())),
        Light::Map(f) => {
            let name = f.file_name().map(|f| f.to_string_lossy().to_string());
            ui.add(egui::Label::new(name.unwrap_or_default()).truncate())
                .on_hover_text(f.display().to_string())
        }
    };
    ui::rows(ui, "render-light", |ui| {
        slide(ui, "Brightness", &mut s.strength, 0.0..=4.0, 2);
        slide(ui, "Turned (°)", &mut s.turn, -180.0..=180.0, 0);
        if s.has_sun() {
            slide(ui, "Sun strength", &mut s.sun, 0.0..=10.0, 2);
            slide(ui, "Sun elevation (°)", &mut s.height, 1.0..=90.0, 0);
            slide(ui, "Soft shadows (°)", &mut s.soft, 0.0..=30.0, 1)
                .on_hover_text(tr("how wide the sun is seen: the real one half a degree"));
        }
    });
}

fn ground_ui(ui: &mut egui::Ui, s: &mut Setup) {
    if !ui::section(ui, tr("Floor and background")) {
        return;
    }
    ui::rows(ui, "render-ground", |ui| {
        ui::named(ui, tr("Floor under the model"));
        ui.horizontal(|ui| {
            let name = |g| match g {
                Ground::None => tr("none"),
                Ground::Matte => tr("matte"),
                Ground::Polished => tr("polished"),
            };
            ui::list(ui, "render-floor", 110.0)
                .selected_text(name(s.floor))
                .show_ui(ui, |ui| {
                    for g in [Ground::None, Ground::Matte, Ground::Polished] {
                        ui.selectable_value(&mut s.floor, g, name(g));
                    }
                });
            if s.floor != Ground::None && s.behind == Behind::Light {
                ui.color_edit_button_rgb(&mut s.floor_color);
            }
        });
        ui.end_row();
        ui::named(ui, tr("Behind it"));
        ui.horizontal(|ui| {
            let name = |b: &Behind| match b {
                Behind::Light => tr("where the light is"),
                Behind::Color(_) => tr("a color"),
                Behind::Nothing => tr("nothing (clear)"),
            };
            let color = match s.behind {
                Behind::Color(c) => c,
                _ => [1.0; 3],
            };
            ui::list(ui, "render-behind", 140.0)
                .selected_text(name(&s.behind))
                .show_ui(ui, |ui| {
                    for b in [Behind::Light, Behind::Color(color), Behind::Nothing] {
                        ui.selectable_value(&mut s.behind, b, name(&b));
                    }
                });
            if let Behind::Color(c) = &mut s.behind {
                ui.color_edit_button_rgb(c);
            }
        });
        ui.end_row();
    });
    if s.behind != Behind::Light && s.floor != Ground::None {
        ui.small(tr("Of the floor only the shadow on it is seen."));
    }
}

fn camera_ui(ui: &mut egui::Ui, s: &mut Setup) {
    if !ui::section(ui, tr("Camera")) {
        return;
    }
    ui::rows(ui, "render-camera", |ui| {
        slide(ui, "Out of focus", &mut s.blur, 0.0..=1.0, 2)
            .on_hover_text(tr("how much is blurred before and behind what is sharp"));
        slide(ui, "Exposure", &mut s.exposure, 0.1..=4.0, 2);
        ui::named(ui, tr("Colors"));
        let name = |plain| match plain {
            true => tr("as they are"),
            false => tr("as on film"),
        };
        ui::list(ui, "render-colors", 140.0)
            .selected_text(name(s.plain_colors))
            .show_ui(ui, |ui| {
                for plain in [false, true] {
                    ui.selectable_value(&mut s.plain_colors, plain, name(plain));
                }
            });
        ui.end_row();
    });
    ui.small(tr("Click in the picture on what is to be sharp."));
}

fn picture_ui(ui: &mut egui::Ui, s: &mut Setup) {
    if !ui::section(ui, tr("Picture")) {
        return;
    }
    ui::rows(ui, "render-picture", |ui| {
        let sizes = [
            ("HD", [1280, 720]),
            ("Full HD", [1920, 1080]),
            ("4K", [3840, 2160]),
            ("1 : 1", [1080, 1080]),
            ("9 : 16", [1080, 1920]),
            ("A4, 300 dpi", [3508, 2480]),
        ];
        ui::named(ui, tr("Size (px)"));
        let now = sizes.iter().find(|(_, of)| *of == s.size);
        ui::list(ui, "render-size", 140.0)
            .selected_text(now.map_or(tr("another"), |(n, _)| *n))
            .show_ui(ui, |ui| {
                for (name, of) in sizes {
                    ui.selectable_value(&mut s.size, of, name);
                }
            });
        ui.end_row();
        ui.label("");
        ui.horizontal(|ui| {
            for k in 0..2 {
                if k == 1 {
                    ui.label("×");
                }
                let other = s.size[1 - k].max(1);
                let most = (MOST / other).clamp(16, 8192);
                ui.add(egui::DragValue::new(&mut s.size[k]).range(16..=most));
            }
        });
        ui.end_row();
        let all = [
            (tr("Quick"), 16),
            (tr("Good"), 64),
            (tr("Fine"), 256),
            (tr("Best"), 1024),
        ];
        ui::named(ui, tr("Quality"));
        let now = all.iter().find(|(_, n)| *n == s.samples);
        ui::list(ui, "render-samples", 140.0)
            .selected_text(now.map_or(tr("another"), |(n, _)| *n))
            .show_ui(ui, |ui| {
                for (name, n) in all {
                    ui.selectable_value(&mut s.samples, n, name);
                }
            });
        ui.end_row();
        ui::named(ui, tr("Samples per pixel"));
        ui.add(egui::DragValue::new(&mut s.samples).range(1..=16384));
        ui.end_row();
    });
    ui.checkbox(&mut s.clean, tr("Smooth the grain away"));
    ui.small(tr("Bodies without a look of their own:"));
    ui::rows(ui, "render-plain", |ui| {
        slide(ui, "Metallic", &mut s.metallic, 0.0..=1.0, 2);
        slide(ui, "Roughness", &mut s.roughness, 0.02..=1.0, 2);
    });
}

/// The picture, as large as there is room.
fn canvas(ui: &mut egui::Ui, st: &RenderState, s: &Setup, high: f32, ask: &mut Option<Ask>) {
    let pal = ui::palette(ui.ctx());
    let room = vec2(ui.available_width(), high);
    let (all, _) = ui.allocate_exact_size(room, Sense::hover());
    ui.painter().rect_filled(all, 6.0, pal.panel);
    let Some(t) = &st.texture else {
        let text = match st.job.is_some() {
            true => tr("The first pass is on its way…"),
            false => tr("Press Render: the picture appears at once and gets better pass by pass, and it follows what you change."),
        };
        let at = all.shrink(40.0);
        let galley = ui.painter().layout(
            text.into(),
            egui::FontId::proportional(14.0),
            pal.text_dim,
            at.width(),
        );
        ui.painter()
            .galley(at.center() - 0.5 * galley.size(), galley, pal.text_dim);
        return;
    };
    let size = t.size_vec2();
    let k = (room.x / size.x).min(room.y / size.y);
    let rect = Rect::from_center_size(all.center(), size * k);
    if st.image.as_ref().is_some_and(|i| !i.alpha.is_empty()) {
        // (what is clear shows squares)
        let side = 10.0;
        let dark = ui.visuals().dark_mode;
        let (a, b) = match dark {
            true => (Color32::from_gray(52), Color32::from_gray(68)),
            false => (Color32::from_gray(255), Color32::from_gray(226)),
        };
        let paint = ui.painter().with_clip_rect(rect);
        paint.rect_filled(rect, 0.0, a);
        for y in 0..(rect.height() / side).ceil() as usize {
            for x in (y % 2..(rect.width() / side).ceil() as usize).step_by(2) {
                let at = rect.min + vec2(x as f32, y as f32) * side;
                paint.rect_filled(Rect::from_min_size(at, vec2(side, side)), 0.0, b);
            }
        }
    }
    egui::Image::new((t.id(), rect.size())).paint_at(ui, rect);
    let resp = ui.interact(rect, ui.scope_id().with("render-picture"), Sense::click());
    if let Some(p) = resp.interact_pointer_pos().filter(|_| resp.clicked()) {
        let at = (p - rect.min) / rect.size();
        *ask = Some(Ask::Sharp([at.x, at.y]));
    }
    // (a ring on what is sharp)
    let (Some(f), Some((_, view, _))) = (s.focus.filter(|_| s.blur > 0.0), &st.of) else {
        return;
    };
    if resp.hovered() {
        let d = nurbix_nurbs::Vec3::new(f[0], f[1], f[2]) - view.eye;
        if let Some([x, y]) = view.place(d) {
            let at = rect.min + vec2(x as f32, y as f32) * rect.size();
            for (w, c) in [(3.0, Color32::from_black_alpha(120)), (1.5, pal.accent)] {
                ui.painter().circle_stroke(at, 9.0, Stroke::new(w, c));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nurbix_mesh::render::Material;
    use nurbix_mesh::shapes::sphere;
    use nurbix_nurbs::Vec3;

    const TILE: [usize; 2] = [160, 110];

    fn light(s: Studio) -> Image {
        let ball = |r: f64, at: [f64; 2], material: Material| {
            let mut m = sphere(r, 96);
            for v in &mut m.vertices {
                *v += Vec3::new(at[0], at[1], r);
            }
            m.compute_normals();
            Object {
                mesh: m,
                material,
                ..Object::default()
            }
        };
        let objects = [
            ball(
                1.0,
                [-0.35, 0.0],
                Material {
                    color: [0.30, 0.42, 0.62],
                    roughness: 0.35,
                    ..Material::default()
                },
            ),
            ball(
                0.55,
                [1.15, -0.75],
                Material {
                    color: [0.9; 3],
                    metallic: 1.0,
                    roughness: 0.08,
                    ..Material::default()
                },
            ),
        ];
        let view = View {
            eye: Vec3::new(1.5, -6.5, 2.6),
            target: Vec3::new(0.25, 0.0, 0.75),
            up: Vec3::new(0.0, 0.0, 1.0),
            fov_y: 0.48,
            width: TILE[0],
            height: TILE[1],
        };
        let mut setup = Setup {
            samples: 1024,
            ..Setup::default()
        };
        setup.lit(s);
        render(&objects, &view, &setup.settings(&view).unwrap())
    }

    /// Draws the pictures of the lights anew, after one of them changed:
    /// `cargo test --release -p nurbix lights -- --ignored`.
    #[test]
    #[ignore]
    fn lights() {
        let [w, h] = TILE;
        let n = Studio::ALL.len();
        let mut all = image::RgbImage::new((w * n) as u32, h as u32);
        for (k, s) in Studio::ALL.into_iter().enumerate() {
            let one = image::RgbImage::from_raw(w as u32, h as u32, light(s).rgb).unwrap();
            image::imageops::replace(&mut all, &one, (k * w) as i64, 0);
        }
        let mut out = std::io::Cursor::new(Vec::new());
        let jpeg = image::codecs::jpeg::JpegEncoder::new_with_quality(&mut out, 90);
        all.write_with_encoder(jpeg).unwrap();
        let to = concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/lights.jpg");
        std::fs::write(to, out.into_inner()).unwrap();
    }

    #[test]
    fn every_light_has_its_picture() {
        let img = image::load_from_memory(LIGHTS).unwrap();
        let want = [TILE[0] * Studio::ALL.len(), TILE[1]].map(|n| n as u32);
        assert_eq!([img.width(), img.height()], want);
    }
}
