//! A picture under a sketch: a photo, a scan or a catalogue page to draw over. It lies on the
//! sketch's plane by its middle, its width in millimetres and its turn, is kept in the project
//! itself, and takes no part in the solid.

use std::sync::Arc;

/// The longest side kept, in points: more is not seen while drawing.
const MOST: u32 = 2400;
/// Files up to this size are kept as they are.
const KEPT: usize = 3 << 20;

#[derive(Clone, Debug, PartialEq)]
pub struct Picture {
    /// The PNG or JPEG file.
    pub bytes: Arc<[u8]>,
    /// Its size in points.
    pub size: [u32; 2],
    /// Its middle, in the sketch.
    pub at: [f64; 2],
    /// Its width in the sketch.
    pub width: f64,
    /// Degrees, against the clock.
    pub turn: f64,
    /// How strongly it is drawn, 0 to 1.
    pub strength: f64,
    pub shown: bool,
}

impl Picture {
    /// From the bytes of a PNG or JPEG file, upright as its camera says, `width` wide about
    /// the origin.
    pub fn new(file: Vec<u8>, width: f64) -> Result<Picture, String> {
        use image::ImageDecoder;
        let read = image::ImageReader::new(std::io::Cursor::new(&file[..]))
            .with_guessed_format()
            .map_err(|e| e.to_string())?;
        let mut decoder = read.into_decoder().map_err(|e| e.to_string())?;
        let turned = decoder.orientation().map_err(|e| e.to_string())?;
        let mut img = image::DynamicImage::from_decoder(decoder).map_err(|e| e.to_string())?;
        let upright = turned == image::metadata::Orientation::NoTransforms;
        img.apply_orientation(turned);
        let long = img.width().max(img.height());
        if long == 0 {
            return Err("the picture is empty".into());
        }
        let as_is = upright && long <= MOST && file.len() <= KEPT;
        let bytes = if as_is {
            file
        } else {
            if long > MOST {
                img = img.resize(MOST, MOST, image::imageops::FilterType::Triangle);
            }
            let mut out = std::io::Cursor::new(Vec::new());
            if img.color().has_alpha() {
                img.write_to(&mut out, image::ImageFormat::Png)
            } else {
                let jpeg = image::codecs::jpeg::JpegEncoder::new_with_quality(&mut out, 88);
                img.to_rgb8().write_with_encoder(jpeg)
            }
            .map_err(|e| e.to_string())?;
            out.into_inner()
        };
        Ok(Picture {
            bytes: bytes.into(),
            size: [img.width(), img.height()],
            at: [0.0; 2],
            width,
            turn: 0.0,
            strength: 0.6,
            shown: true,
        })
    }

    /// Its points, four bytes (red, green, blue, cover) each.
    pub fn points(&self) -> Option<([usize; 2], Vec<u8>)> {
        let img = image::load_from_memory(&self.bytes).ok()?.to_rgba8();
        let size = [img.width() as usize, img.height() as usize];
        // (more than the graphics card may take was not put there by `new`)
        (size[0].max(size[1]) <= MOST as usize).then(|| (size, img.into_raw()))
    }

    pub fn height(&self) -> f64 {
        self.width * self.size[1] as f64 / self.size[0].max(1) as f64
    }

    /// Its corners in the sketch: upper left, upper right, lower right, lower left.
    pub fn corners(&self) -> [[f64; 2]; 4] {
        let (w, h) = (0.5 * self.width, 0.5 * self.height());
        let (s, c) = self.turn.to_radians().sin_cos();
        [[-w, h], [w, h], [w, -h], [-w, -h]]
            .map(|[x, y]| [self.at[0] + c * x - s * y, self.at[1] + s * x + c * y])
    }

    /// Makes what is `a` to `b` on it `length` long; `a` stays where it is.
    pub fn scale_by(&mut self, a: [f64; 2], b: [f64; 2], length: f64) {
        let now = (b[0] - a[0]).hypot(b[1] - a[1]);
        let k = length / now;
        if !(k.is_finite() && k > 0.0 && now > 0.0) {
            return;
        }
        self.width *= k;
        self.at = [0, 1].map(|i| a[i] + (self.at[i] - a[i]) * k);
    }

    /// Turns it about `a` until `a` to `b` is level or upright, whichever is nearer.
    pub fn straighten(&mut self, a: [f64; 2], b: [f64; 2]) {
        let (x, y) = (b[0] - a[0], b[1] - a[1]);
        if x.hypot(y) <= 0.0 {
            return;
        }
        let is = y.atan2(x).to_degrees();
        let by = (is / 90.0).round() * 90.0 - is;
        let (s, c) = by.to_radians().sin_cos();
        let d = [self.at[0] - a[0], self.at[1] - a[1]];
        self.at = [a[0] + c * d[0] - s * d[1], a[1] + s * d[0] + c * d[1]];
        self.turn = (self.turn + by + 180.0).rem_euclid(360.0) - 180.0;
    }

    /// Makes it `k` times as large about the origin.
    pub fn grow(&mut self, k: f64) {
        self.width *= k;
        self.at = self.at.map(|v| v * k);
    }

    /// Moves it so that what is at `p` comes to the origin.
    pub fn origin_at(&mut self, p: [f64; 2]) {
        self.at = [self.at[0] - p[0], self.at[1] - p[1]];
    }
}

/// Reads standard base64; `None` where it is not.
pub fn from_base64(text: &str) -> Option<Vec<u8>> {
    let mut out = Vec::with_capacity(text.len() / 4 * 3);
    let (mut held, mut bits) = (0u32, 0u32);
    for c in text.trim_end_matches('=').bytes() {
        let v = match c {
            b'A'..=b'Z' => c - b'A',
            b'a'..=b'z' => c - b'a' + 26,
            b'0'..=b'9' => c - b'0' + 52,
            b'+' => 62,
            b'/' => 63,
            _ => return None,
        };
        held = (held << 6 | v as u32) & 0xff_ffff;
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push((held >> bits) as u8);
        }
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A PNG `w` by `h`, dark on its left half.
    pub fn png(w: u32, h: u32) -> Vec<u8> {
        let img = image::RgbImage::from_fn(w, h, |x, _| {
            image::Rgb(if x < w / 2 {
                [20, 20, 20]
            } else {
                [240, 240, 240]
            })
        });
        let mut out = std::io::Cursor::new(Vec::new());
        img.write_to(&mut out, image::ImageFormat::Png).unwrap();
        out.into_inner()
    }

    fn near(a: [f64; 2], b: [f64; 2]) -> bool {
        (a[0] - b[0]).hypot(a[1] - b[1]) < 1e-9
    }

    #[test]
    fn a_picture_is_kept_as_it_is_or_made_small_enough() {
        let file = png(400, 200);
        let p = Picture::new(file.clone(), 100.0).unwrap();
        assert_eq!(&p.bytes[..], &file[..]);
        assert_eq!((p.size, p.height()), ([400, 200], 50.0));
        assert!(near(p.corners()[0], [-50.0, 25.0]) && near(p.corners()[2], [50.0, -25.0]));
        let big = Picture::new(png(4800, 1200), 100.0).unwrap();
        assert_eq!(big.size, [2400, 600]);
        assert_eq!(big.height(), 25.0);
        let (size, dots) = big.points().unwrap();
        assert_eq!((size, dots.len()), ([2400, 600], 2400 * 600 * 4));
        assert!(dots[0] < 60 && dots[2399 * 4] > 200);
        assert!(Picture::new(b"not a picture".to_vec(), 1.0).is_err());
    }

    #[test]
    fn two_points_give_the_scale_and_the_level() {
        let mut p = Picture::new(png(400, 200), 100.0).unwrap();
        p.at = [10.0, 5.0];
        // what is 20 long on it is 50 in truth
        p.scale_by([0.0, 0.0], [20.0, 0.0], 50.0);
        assert!((p.width - 250.0).abs() < 1e-9 && near(p.at, [25.0, 12.5]));
        // (one point twice gives none)
        p.scale_by([1.0, 1.0], [1.0, 1.0], 50.0);
        assert!((p.width - 250.0).abs() < 1e-9);
        // a line that rises by 3 degrees is laid level, one near upright upright
        let mut q = p.clone();
        let (s, c) = 3f64.to_radians().sin_cos();
        q.straighten([0.0, 0.0], [c, s]);
        assert!((q.turn + 3.0).abs() < 1e-9);
        assert!((q.at[0].hypot(q.at[1]) - p.at[0].hypot(p.at[1])).abs() < 1e-9);
        q.straighten([0.0, 0.0], [s, c]);
        assert!(q.turn.abs() < 1e-9 && near(q.at, p.at));
        q.origin_at([25.0, 12.5]);
        assert!(near(q.at, [0.0, 0.0]));
    }

    #[test]
    fn base64_is_read_back() {
        for (t, b) in [
            ("", &b""[..]),
            ("Zg==", b"f"),
            ("Zm8=", b"fo"),
            ("Zm9v", b"foo"),
        ] {
            assert_eq!(from_base64(t).as_deref(), Some(b));
        }
        let all: Vec<u8> = (0..=255).collect();
        assert_eq!(from_base64(&crate::mcp::base64(&all)), Some(all));
        assert_eq!(from_base64("Zm9*"), None);
    }
}
