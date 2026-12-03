//! Create ▸ Relief from image: a grey picture (PNG, JPEG) or a table of numbers (OpenSCAD's
//! `surface()` files) made a solid: its heights on top of a flat base, or as a lithophane (dark
//! thick, light thin) to hold to the light.

use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::Geometry;
use eframe::egui;
use nurbix_mesh::relief::{relief, HeightMap, ReliefParams};
use std::sync::Arc;

/// The relief window: the map read and how it is made a solid.
pub struct ReliefState {
    pub open: bool,
    pub name: String,
    pub map: Option<HeightMap>,
    pub params: ReliefParams,
    /// The most samples along the longer side (the picture averaged down to it).
    pub samples: usize,
}

impl Default for ReliefState {
    fn default() -> Self {
        ReliefState {
            open: false,
            name: String::new(),
            map: None,
            params: ReliefParams::default(),
            samples: 300,
        }
    }
}

/// The height map in the file at `path`: a picture by its grey, or a table of numbers.
pub fn read_map(path: &std::path::Path) -> Result<HeightMap, String> {
    let ext = path
        .extension()
        .map(|e| e.to_string_lossy().to_ascii_lowercase())
        .unwrap_or_default();
    match ext.as_str() {
        "png" | "jpg" | "jpeg" => {
            let img = image::open(path).map_err(|e| e.to_string())?.to_luma8();
            let (w, h) = (img.width() as usize, img.height() as usize);
            HeightMap::from_gray(w, h, img.as_raw())
                .ok_or_else(|| "the picture is smaller than 2 × 2".to_string())
        }
        _ => {
            let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
            HeightMap::read_table(&text)
        }
    }
}

impl NurbixApp {
    /// The relief of the map read, as a new mesh body.
    pub(super) fn relief_create(&mut self) {
        let Some(map) = &self.relief.map else {
            return;
        };
        let map = map.resampled(self.relief.samples);
        let mesh = relief(&map, &self.relief.params);
        let tris = mesh.triangles.len();
        let before = self.bodies.clone();
        let id = self.add(Geometry::Mesh(Arc::new(mesh)), [0.0; 3]);
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
            b.name = if self.relief.params.invert {
                tf!("Lithophane {}", self.relief.name)
            } else {
                tf!("Relief {}", self.relief.name)
            };
        }
        self.push_undo(before);
        self.selected = Some(id);
        self.fit_view();
        self.status = tf!(
            "Relief of {} × {} samples, {} triangles",
            map.w,
            map.h,
            tris
        );
    }

    pub(super) fn relief_dialog_ui(&mut self, ctx: &egui::Context) {
        if !self.relief.open {
            return;
        }
        let (mut pick, mut create, mut close) = (false, false, false);
        let st = &mut *self.relief;
        crate::ui::task_window(ctx, tr("Relief from image"))
            .collapsible(false)
            .resizable(false)
            .show(ctx, |ui| {
                ui.weak(tr(
                    "A grey picture (PNG, JPEG) or a table of numbers made a solid: its heights \
                     on a flat base. A lithophane is turned over in tone: dark thick, light thin.",
                ));
                ui.horizontal(|ui| {
                    pick = ui.button(tr("Open picture or table…")).clicked();
                    if let Some(m) = &st.map {
                        ui.label(format!("{} ({} × {})", st.name, m.w, m.h));
                    }
                });
                let p = &mut st.params;
                egui::Grid::new("relief").num_columns(2).show(ui, |ui| {
                    ui.label(tr("Width"));
                    ui.add(
                        egui::DragValue::new(&mut p.width)
                            .speed(0.5)
                            .range(1.0..=10_000.0)
                            .suffix(" mm"),
                    );
                    ui.end_row();
                    ui.label(tr("Base"));
                    ui.add(
                        egui::DragValue::new(&mut p.base)
                            .speed(0.05)
                            .range(0.0..=1000.0)
                            .suffix(" mm"),
                    )
                    .on_hover_text(tr("the thickness under the lowest point"));
                    ui.end_row();
                    ui.label(tr("Relief height"));
                    ui.add(
                        egui::DragValue::new(&mut p.height)
                            .speed(0.05)
                            .range(0.0..=1000.0)
                            .suffix(" mm"),
                    )
                    .on_hover_text(tr(
                        "how much higher the highest point stands than the lowest",
                    ));
                    ui.end_row();
                    ui.label(tr("Samples"));
                    ui.add(
                        egui::DragValue::new(&mut st.samples)
                            .speed(5)
                            .range(8..=2000),
                    )
                    .on_hover_text(tr(
                        "the most along the longer side: the picture is averaged down to it",
                    ));
                    ui.end_row();
                    ui.label("");
                    ui.checkbox(&mut p.invert, tr("Lithophane (dark thick, light thin)"));
                    ui.end_row();
                });
                ui.horizontal(|ui| {
                    if ui
                        .button(tr("Lithophane preset"))
                        .on_hover_text(tr("100 mm wide, 0.8 mm base, 2.4 mm relief, inverted"))
                        .clicked()
                    {
                        st.params = ReliefParams {
                            width: 100.0,
                            base: 0.8,
                            height: 2.4,
                            invert: true,
                        };
                    }
                });
                ui.horizontal(|ui| {
                    create = ui
                        .add_enabled(st.map.is_some(), egui::Button::new(tr("Create")))
                        .clicked();
                    close = ui.button(tr("Close")).clicked();
                });
            });
        if pick {
            if let Some(path) = rfd::FileDialog::new()
                .add_filter(
                    tr("Picture or table"),
                    &["png", "jpg", "jpeg", "dat", "txt", "csv"],
                )
                .pick_file()
            {
                match read_map(&path) {
                    Ok(map) => {
                        self.relief.name = path
                            .file_stem()
                            .map(|n| n.to_string_lossy().into_owned())
                            .unwrap_or_default();
                        self.relief.map = Some(map);
                    }
                    Err(e) => self.status = tf!("Relief: cannot read the file: {}", e),
                }
            }
        }
        if create {
            self.relief_create();
        }
        if close {
            self.relief.open = false;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_picture_and_a_table_are_read_as_height_maps() {
        let dir = std::env::temp_dir().join(format!("nurbix-relief-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        // a 3 × 2 grey picture: black, grey, white over white, grey, black
        let png = dir.join("p.png");
        image::save_buffer(
            &png,
            &[0, 128, 255, 255, 128, 0],
            3,
            2,
            image::ColorType::L8,
        )
        .unwrap();
        let m = read_map(&png).unwrap();
        assert_eq!((m.w, m.h, m.lo, m.hi), (3, 2, 0.0, 255.0));
        assert_eq!(m.z, vec![0.0, 128.0, 255.0, 255.0, 128.0, 0.0]);
        let dat = dir.join("t.dat");
        std::fs::write(&dat, "# OpenSCAD surface\n0 1\n2 3\n").unwrap();
        let t = read_map(&dat).unwrap();
        assert_eq!((t.w, t.h, t.lo, t.hi), (2, 2, 0.0, 3.0));
        assert!(read_map(&dir.join("missing.png")).is_err());
        std::fs::remove_dir_all(&dir).ok();
    }
}
