//! The program's icon (assets/icons, made by assets/make_icons.py), built into the binary: the
//! window's icon and the logo the welcome card and About show.

use eframe::egui;

/// The icon at 256 px (the window's) and at 128 px (the logo, drawn at up to 64 px on screens
/// of up to twice the density).
const ICON_256: &[u8] = include_bytes!("../../../../assets/icons/nurbix-256.png");
const ICON_128: &[u8] = include_bytes!("../../../../assets/icons/nurbix-128.png");

fn decode(png: &[u8]) -> Option<image::RgbaImage> {
    image::load_from_memory_with_format(png, image::ImageFormat::Png)
        .ok()
        .map(|i| i.to_rgba8())
}

/// The window's icon (none if it could not be read, which the tests rule out).
pub fn window_icon() -> Option<egui::IconData> {
    let img = decode(ICON_256)?;
    Some(egui::IconData {
        width: img.width(),
        height: img.height(),
        rgba: img.into_raw(),
    })
}

/// The logo as a texture, made once per context.
pub fn logo(ctx: &egui::Context) -> Option<egui::TextureHandle> {
    let id = egui::Id::unique("nurbix-logo");
    if let Some(t) = ctx.data(|d| d.get_temp::<egui::TextureHandle>(id)) {
        return Some(t);
    }
    let img = decode(ICON_128)?;
    let size = [img.width() as usize, img.height() as usize];
    let color = egui::ColorImage::from_rgba_unmultiplied(size, img.as_raw());
    let tex = ctx.load_texture("nurbix-logo", color, egui::TextureOptions::LINEAR);
    ctx.data_mut(|d| d.insert_temp(id, tex.clone()));
    Some(tex)
}

/// The logo `size` points across, as a widget.
pub fn logo_image(ui: &mut egui::Ui, size: f32) -> egui::Response {
    match logo(ui.ctx()) {
        Some(tex) => ui.add(egui::Image::new((tex.id(), egui::vec2(size, size)))),
        None => ui.allocate_response(egui::vec2(size, size), egui::Sense::hover()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_built_in_icons_read_as_square_images_with_a_clear_outside() {
        for (png, side) in [(ICON_256, 256), (ICON_128, 128)] {
            let img = decode(png).expect("a PNG");
            assert_eq!((img.width(), img.height()), (side, side));
            // the rounded tile leaves the corners transparent and the middle opaque
            assert_eq!(img.get_pixel(0, 0)[3], 0);
            assert_eq!(img.get_pixel(side / 2, side / 2)[3], 255);
        }
        let icon = window_icon().expect("the window's icon");
        assert_eq!(icon.rgba.len(), (icon.width * icon.height * 4) as usize);
    }
}
