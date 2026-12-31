//! The picture under the sketch, in the sketcher: put there, drawn, and brought to its true
//! size by two points a known way apart.

use super::*;
use crate::i18n::{tf, tr};
use crate::picture::Picture;

/// What the next clicks on the canvas are for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Ask {
    Scale,
    Straighten,
    Origin,
}

/// The picture's side of the sketcher.
#[derive(Default)]
pub struct Underlay {
    asking: Option<Ask>,
    points: Vec<[f64; 2]>,
    /// The true length between two points taken on the picture.
    length: f64,
    /// The picture as the graphics card has it (nothing where it cannot be read), and which it
    /// is of.
    drawn: Option<(std::sync::Arc<[u8]>, Option<egui::TextureHandle>)>,
    error: Option<String>,
}

impl SketchSession {
    /// Puts the picture in `path` under the sketch, across most of what is seen.
    pub fn put_picture(&mut self, path: &std::path::Path) {
        let wide = (400.0 / self.scale).max(1e-3);
        let made = std::fs::read(path)
            .map_err(|e| e.to_string())
            .and_then(|file| Picture::new(file, wide));
        match made {
            Ok(mut p) => {
                self.snap();
                // (another picture for one that was there lies as that did)
                match &self.data.picture {
                    Some(old) => {
                        (p.at, p.width, p.turn) = (old.at, old.width, old.turn);
                        p.strength = old.strength;
                    }
                    None => p.at = self.center,
                }
                self.data.picture = Some(p);
                self.underlay = Underlay::default();
            }
            Err(e) => self.underlay.error = Some(tf!("Cannot read the picture: {}", e)),
        }
    }

    /// The ribbon's button: asks for a picture, or shows and hides the one that is there.
    pub(super) fn picture_button(&mut self) {
        if let Some(p) = &mut self.data.picture {
            p.shown = !p.shown;
        } else if let Some(f) = picked_file() {
            self.put_picture(&f);
        }
    }

    /// Whether the clicks on the canvas are the picture's now.
    pub(super) fn asks_for_picture(&self) -> bool {
        self.underlay.asking.is_some() && self.data.picture.is_some()
    }

    /// A click on the canvas while the picture asks for points.
    pub(super) fn picture_click(&mut self, at: [f64; 2]) {
        let Some(ask) = self.underlay.asking else {
            return;
        };
        let u = &mut self.underlay;
        if u.points.len() >= 2 {
            u.points.clear();
        }
        u.points.push(at);
        match (ask, &u.points[..]) {
            (Ask::Origin, _) => self.picture_set(|p| p.origin_at(at)),
            (Ask::Straighten, &[a, b]) => self.picture_set(|p| p.straighten(a, b)),
            (Ask::Scale, &[a, b]) => u.length = (b[0] - a[0]).hypot(b[1] - a[1]),
            _ => {}
        }
    }

    /// Lays the picture as `how` says, one step of the work; no more points are asked for.
    fn picture_set(&mut self, how: impl FnOnce(&mut Picture)) {
        self.snap();
        if let Some(p) = &mut self.data.picture {
            how(p);
        }
        self.underlay.asking = None;
        self.underlay.points.clear();
    }

    /// Esc: no more points are asked for.
    pub(super) fn picture_escape(&mut self) {
        self.underlay.points.clear();
        self.underlay.asking = None;
    }

    /// Draws the picture, under the grid.
    pub(super) fn picture_draw(
        &mut self,
        ctx: &egui::Context,
        painter: &egui::Painter,
        rect: Rect,
    ) {
        let Some(p) = self.data.picture.as_ref().filter(|p| p.shown) else {
            return;
        };
        let same = |d: &(std::sync::Arc<[u8]>, _)| std::sync::Arc::ptr_eq(&d.0, &p.bytes);
        if !self.underlay.drawn.as_ref().is_some_and(same) {
            let texture = p.points().map(|(size, dots)| {
                let img = egui::ColorImage::from_rgba_unmultiplied(size, &dots);
                ctx.load_texture("sketch-picture", img, egui::TextureOptions::LINEAR)
            });
            if texture.is_none() {
                self.underlay.error = Some(tr("The picture in the project cannot be read.").into());
            }
            self.underlay.drawn = Some((p.bytes.clone(), texture));
        }
        let Some((_, Some(texture))) = &self.underlay.drawn else {
            return;
        };
        let mut mesh = egui::Mesh::with_texture(texture.id());
        let tint = Color32::WHITE.gamma_multiply(p.strength.clamp(0.0, 1.0) as f32);
        for (c, uv) in p
            .corners()
            .iter()
            .zip([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])
        {
            mesh.vertices.push(egui::epaint::Vertex {
                pos: self.to_screen(rect, *c),
                uv: Pos2::new(uv[0], uv[1]),
                color: tint,
            });
        }
        mesh.add_triangle(0, 1, 2);
        mesh.add_triangle(0, 2, 3);
        painter.add(egui::Shape::mesh(mesh));
    }

    /// The points taken on the picture, over everything.
    pub(super) fn picture_marks(&self, painter: &egui::Painter, rect: Rect, to: Option<[f64; 2]>) {
        let u = &self.underlay;
        if u.asking.is_none() {
            return;
        }
        let col = Color32::from_rgb(235, 60, 130);
        let mut pts = u.points.clone();
        if pts.len() == 1 {
            pts.extend(to);
        }
        let pts: Vec<Pos2> = pts.iter().map(|p| self.to_screen(rect, *p)).collect();
        for p in &pts {
            painter.circle_stroke(*p, 5.0, Stroke::new(1.5_f32, col));
        }
        if let [a, b] = pts[..] {
            painter.line_segment([a, b], Stroke::new(1.5_f32, col));
        }
    }

    /// The picture's part of the side panel.
    pub(super) fn picture_ui(&mut self, ui: &mut egui::Ui) {
        let pal = crate::ui::palette(ui.ctx());
        if let Some(e) = &self.underlay.error {
            ui.colored_label(pal.warn, e);
        }
        let Some(was) = self.data.picture.clone() else {
            ui.weak(tr(
                "A photo or a scan to draw over; it is kept in the project.",
            ));
            if ui.button(tr("Picture under the sketch…")).clicked() {
                if let Some(f) = picked_file() {
                    self.put_picture(&f);
                }
            }
            return;
        };
        let mut p = was.clone();
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut p.shown, tr("Show"));
            ui.add(
                egui::Slider::new(&mut p.strength, 0.05..=1.0)
                    .show_value(false)
                    .text(tr("Opacity")),
            );
        });
        // (a step of the work begins with the drag, or with the first figure typed)
        let mut begun = false;
        let mut begins = |r: egui::Response| begun |= r.drag_started() || r.gained_focus();
        crate::ui::rows(ui, "sketch-picture", |ui| {
            ui.label(tr("Width"));
            let field = crate::units::len(&mut p.width).speed(0.1);
            begins(ui.add(field.range(1e-3..=1e6)));
            ui.end_row();
            ui.label(tr("Middle"));
            ui.horizontal(|ui| {
                for v in &mut p.at {
                    begins(ui.add(crate::units::len(v).speed(0.1).range(-1e6..=1e6)));
                }
            });
            ui.end_row();
            ui.label(tr("Turn"));
            let field = egui::DragValue::new(&mut p.turn).speed(0.1);
            begins(ui.add(field.range(-180.0..=180.0).suffix("°")));
            ui.end_row();
        });
        if begun {
            self.snap();
        }
        // (its size is given: the first dimension does not scale the drawing any more)
        self.first &= p.width == was.width;
        self.data.picture = Some(p);
        ui.horizontal_wrapped(|ui| {
            for (ask, name, how) in [
                (
                    Ask::Scale,
                    "True size",
                    "click two points on the picture whose distance you know, then type it",
                ),
                (
                    Ask::Straighten,
                    "Straighten",
                    "click two points on a line of the picture that is level or upright in truth",
                ),
                (
                    Ask::Origin,
                    "Origin here",
                    "click the point of the picture that comes to the sketch's origin",
                ),
            ] {
                let u = &mut self.underlay;
                let on = u.asking == Some(ask);
                let button = ui.selectable_label(on, tr(name));
                if button.on_hover_text(tr(how)).clicked() {
                    u.asking = (!on).then_some(ask);
                    u.points.clear();
                }
            }
        });
        match (self.underlay.asking, &self.underlay.points[..]) {
            (Some(Ask::Scale), &[a, b]) => {
                let mut apply = false;
                let length = &mut self.underlay.length;
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("True distance"));
                    let field = crate::units::len(length).speed(0.1);
                    let typed = ui.add(field.range(1e-6..=1e6));
                    apply = typed.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                    apply |= ui.button(tr("Apply")).clicked();
                });
                if apply {
                    let length = self.underlay.length;
                    self.first = false;
                    self.picture_set(|p| p.scale_by(a, b, length));
                }
            }
            (Some(Ask::Origin), _) => {
                ui.weak(tr("Click a point of the picture."));
            }
            (Some(_), pts) => {
                ui.weak(tr(if pts.is_empty() {
                    "Click the first point on the picture."
                } else {
                    "Click the second point."
                }));
            }
            _ => {}
        }
        ui.horizontal_wrapped(|ui| {
            if ui.button(tr("Another picture…")).clicked() {
                if let Some(f) = picked_file() {
                    self.put_picture(&f);
                }
            }
            if ui.button(tr("Remove")).clicked() {
                self.snap();
                self.data.picture = None;
                self.underlay = Underlay::default();
            }
        });
    }
}

fn picked_file() -> Option<std::path::PathBuf> {
    rfd::FileDialog::new()
        .add_filter(tr("Picture"), &["png", "jpg", "jpeg"])
        .pick_file()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sketch::{SketchData, SketchOp, SketchPlane};

    fn session() -> SketchSession {
        let mut file = std::io::Cursor::new(Vec::new());
        image::RgbImage::new(40, 20)
            .write_to(&mut file, image::ImageFormat::Png)
            .unwrap();
        let mut data = SketchData::new(SketchPlane::Xy);
        data.picture = Some(Picture::new(file.into_inner(), 40.0).unwrap());
        SketchSession::new(data, None, SketchOp::Extrude { depth: 1.0 })
    }

    #[test]
    fn the_picture_takes_the_clicks_it_asks_for_and_is_undone() {
        let mut s = session();
        s.underlay.asking = Some(Ask::Origin);
        assert!(s.asks_for_picture());
        s.picture_click([10.0, 5.0]);
        assert!(!s.asks_for_picture());
        let at = |s: &SketchSession| s.data.picture.as_ref().map(|p| p.at);
        assert_eq!(at(&s), Some([-10.0, -5.0]));
        // hidden since: undo moves it back but does not show it again
        s.picture_button();
        s.undo_step();
        assert_eq!(at(&s), Some([0.0, 0.0]));
        assert!(!s.data.picture.as_ref().unwrap().shown);
        s.redo_step();
        assert_eq!(at(&s), Some([-10.0, -5.0]));
        // two points for the scale wait for the length, a third begins anew
        s.underlay.asking = Some(Ask::Scale);
        s.picture_click([0.0, 0.0]);
        s.picture_click([3.0, 4.0]);
        assert_eq!((s.underlay.length, s.underlay.points.len()), (5.0, 2));
        s.picture_click([1.0, 1.0]);
        assert_eq!(s.underlay.points, [[1.0, 1.0]]);
        s.picture_escape();
        assert!(!s.asks_for_picture());
    }

    #[test]
    fn the_first_size_scales_the_picture_with_what_is_drawn_on_it() {
        let mut s = session();
        s.first = true;
        s.tool = Tool::Line;
        s.draw_click([0.0, 0.0], false);
        s.draw_click([10.0, 0.0], false);
        s.sel = vec![Item::L(nurbix_solver::Line(0))];
        s.apply("dimension");
        s.set_dimension(s.data.sk.constraints().len() - 1, "25");
        let p = s.data.picture.as_ref().unwrap();
        assert!((p.width - 100.0).abs() < 1e-9);
        s.undo_step();
        assert_eq!(s.data.picture.as_ref().unwrap().width, 40.0);
    }
}
