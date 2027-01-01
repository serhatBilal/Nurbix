//! How a picture of the model is made: the light round it, the floor, what is behind, the
//! camera's lens, and how good it gets. Kept with the project.

use nurbix_mesh::light::{Env, Studio};
use nurbix_mesh::render::{Backdrop, Floor, Settings, Tone, View};
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::SystemTime;

/// Where the light comes from: one of the program's own, or a picture of all directions.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(from = "String", into = "String")]
pub enum Light {
    Of(Studio),
    Map(PathBuf),
}

const FILE: &str = "file:";

impl From<String> for Light {
    fn from(s: String) -> Light {
        match s.strip_prefix(FILE) {
            Some(f) => Light::Map(f.into()),
            None => Light::Of(Studio::named(&s).unwrap_or(Studio::Daylight)),
        }
    }
}

impl From<Light> for String {
    fn from(l: Light) -> String {
        match l {
            Light::Of(s) => s.name().into(),
            Light::Map(p) => format!("{FILE}{}", p.display()),
        }
    }
}

/// The floor under the model.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Ground {
    None,
    Matte,
    Polished,
}

/// What is seen behind it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Behind {
    Light,
    Color([f32; 3]),
    Nothing,
}

/// The most points a picture has.
pub const MOST: usize = 9_500_000;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Setup {
    pub size: [usize; 2],
    /// Paths per point, and whether what grain they leave is smoothed away.
    pub samples: usize,
    pub clean: bool,
    pub light: Light,
    /// How many times its light.
    pub strength: f64,
    /// Turned about the upright axis (degrees): of the sky where the sun stands, of a studio
    /// from the one who looks.
    pub turn: f64,
    /// The sun: how strong, how high (degrees), and how wide it is seen (degrees).
    pub sun: f64,
    pub height: f64,
    pub soft: f64,
    pub floor: Ground,
    pub floor_color: [f32; 3],
    pub behind: Behind,
    /// How much is out of focus (0 to 1), and the point of the model that is sharp; none for
    /// what the view turns about.
    pub blur: f64,
    pub focus: Option<[f64; 3]>,
    pub exposure: f64,
    /// Colours as they are, in place of those of a film.
    pub plain_colors: bool,
    /// What bodies without a look of their own are of.
    pub metallic: f64,
    pub roughness: f64,
}

impl Default for Setup {
    fn default() -> Self {
        Setup {
            size: [1280, 720],
            samples: 64,
            clean: true,
            light: Light::Of(Studio::Daylight),
            strength: 1.0,
            // (from the side away from the isometric view: shadows fall where they show)
            turn: 35.0,
            sun: 3.0,
            height: 45.0,
            soft: 1.0,
            floor: Ground::Matte,
            floor_color: [0.8; 3],
            behind: Behind::Light,
            blur: 0.0,
            focus: None,
            exposure: 1.0,
            plain_colors: false,
            metallic: 0.0,
            roughness: 0.45,
        }
    }
}

impl Setup {
    /// The light `s` with what goes with it.
    pub fn lit(&mut self, s: Studio) {
        self.light = Light::Of(s);
        self.strength = 1.0;
        let usual = Setup::default();
        let (sun, height, _) = s.sun().unwrap_or((0.0, usual.height, [1.0; 3]));
        (self.sun, self.height) = (sun, height);
        self.turn = if s.follows() { 0.0 } else { usual.turn };
        self.exposure = 1.0;
        (self.floor, self.floor_color) = match s {
            Studio::White => (Ground::Matte, [0.93; 3]),
            Studio::Dark => (Ground::Polished, [0.22; 3]),
            Studio::Softboxes => (Ground::Polished, [0.72; 3]),
            _ => (Ground::Matte, usual.floor_color),
        };
        self.plain_colors = s.follows();
    }

    /// The light from a picture of all directions.
    pub fn lit_by(&mut self, file: PathBuf) {
        self.light = Light::Map(file);
        (self.strength, self.turn, self.sun, self.exposure) = (1.0, 0.0, 0.0, 1.0);
    }

    /// Whether there is a sun to set.
    pub fn has_sun(&self) -> bool {
        match &self.light {
            Light::Of(s) => s.sun().is_some(),
            Light::Map(_) => true,
        }
    }

    /// The setup with every value in its bounds (a project file may say anything).
    pub fn sound(&self) -> Setup {
        let usual = Setup::default();
        let within = |v: f64, lo: f64, hi: f64, usual: f64| match v.is_finite() {
            true => v.clamp(lo, hi),
            false => usual,
        };
        let [w, h] = self.size.map(|n| n.clamp(16, 8192));
        let most = (w * h) as f64 / MOST as f64;
        let size = match most > 1.0 {
            true => [w, h].map(|n| ((n as f64 / most.sqrt()) as usize).max(16)),
            false => [w, h],
        };
        Setup {
            size,
            samples: self.samples.clamp(1, 16384),
            strength: within(self.strength, 0.0, 100.0, 1.0),
            turn: within(self.turn, -360.0, 360.0, 0.0),
            sun: within(self.sun, 0.0, 100.0, usual.sun),
            height: within(self.height, 1.0, 90.0, usual.height),
            soft: within(self.soft, 0.0, 60.0, usual.soft),
            blur: within(self.blur, 0.0, 1.0, 0.0),
            focus: self.focus.filter(|p| p.iter().all(|x| x.is_finite())),
            exposure: within(self.exposure, 0.01, 100.0, 1.0),
            metallic: within(self.metallic, 0.0, 1.0, 0.0),
            roughness: within(self.roughness, 0.02, 1.0, usual.roughness),
            ..self.clone()
        }
    }

    /// What the renderer makes the picture from `view` by. Reads the light's file.
    pub fn settings(&self, view: &View) -> Result<Settings, String> {
        let me = self.sound();
        let map = map_of(&me.light)?;
        let back = view.eye - view.target;
        let follows = matches!(me.light, Light::Of(s) if s.follows());
        let turn = match follows {
            true => back.y.atan2(back.x),
            false => 0.0,
        } + me.turn.to_radians();
        let (a, e) = (me.turn.to_radians(), me.height.to_radians());
        let sun = match &me.light {
            Light::Of(s) => s.sun().map(|(_, _, c)| c),
            Light::Map(_) => Some([1.0; 3]),
        };
        let line = |c: [f32; 3]| c.map(|x| nurbix_mesh::look::light_of(f64::from(x)));
        let far = back.length();
        let focus = me.focus.map_or(far, |[x, y, z]| {
            (view.eye - Vec3::new(x, y, z)).dot(back) / far.max(1e-300)
        });
        // (behind the camera nothing is sharp)
        let focus = if focus > 1e-3 * far { focus } else { far };
        Ok(Settings {
            samples: me.samples,
            sun: Vec3::new(e.cos() * a.cos(), e.cos() * a.sin(), e.sin()),
            sun_power: sun.map_or(0.0, |_| me.sun),
            sun_color: sun.unwrap_or([1.0; 3]),
            sun_size: me.soft,
            sky: match map {
                Some(_) => me.strength,
                None => 0.6 * me.strength,
            },
            map,
            turn,
            floor: match me.floor {
                Ground::None => None,
                Ground::Matte => Some(1.0),
                Ground::Polished => Some(0.28),
            }
            .map(|roughness| Floor {
                color: line(me.floor_color),
                roughness,
            }),
            backdrop: match me.behind {
                Behind::Light => Backdrop::Light,
                Behind::Color(c) => Backdrop::Plain(c),
                Behind::Nothing => Backdrop::Clear,
            },
            lens: 0.04 * me.blur * me.blur.sqrt() * focus,
            focus,
            exposure: me.exposure,
            tone: match me.plain_colors {
                true => Tone::True,
                false => Tone::Film,
            },
            clean: me.clean,
            ..Settings::default()
        })
    }

    /// What bodies without a look of their own are of.
    pub fn plain(&self) -> crate::look::Finish {
        crate::look::Finish {
            metallic: self.metallic as f32,
            roughness: self.roughness as f32,
            ..Default::default()
        }
    }
}

type Kept = (Light, Option<SystemTime>, Arc<Env>);

/// The map of a light; the one used last is kept.
fn map_of(l: &Light) -> Result<Option<Arc<Env>>, String> {
    static LAST: Mutex<Option<Kept>> = Mutex::new(None);
    let when = match l {
        Light::Of(Studio::Daylight) => return Ok(None),
        Light::Of(_) => None,
        Light::Map(p) => std::fs::metadata(p).and_then(|m| m.modified()).ok(),
    };
    let kept = || LAST.lock().unwrap_or_else(|e| e.into_inner());
    if let Some((_, _, map)) = kept().as_ref().filter(|(of, at, _)| of == l && *at == when) {
        return Ok(Some(map.clone()));
    }
    let map = Arc::new(match l {
        Light::Of(s) => s.map(),
        Light::Map(p) => read_map(p)?.evened(),
    });
    *kept() = Some((l.clone(), when, map.clone()));
    Ok(Some(map))
}

/// A picture of all directions: Radiance, or a PNG or JPEG one (which has no light brighter
/// than white).
fn read_map(path: &Path) -> Result<Env, String> {
    let bytes =
        std::fs::read(path).map_err(|e| format!("'{}' is not read: {e}", path.display()))?;
    if bytes.starts_with(b"#?") {
        return Env::read_hdr(&bytes);
    }
    let img = image::load_from_memory(&bytes)
        .map_err(|_| format!("'{}' is no HDR, PNG or JPEG picture", path.display()))?
        .to_rgb8();
    let size = [img.width() as usize, img.height() as usize];
    if size[0] * size[1] > 1 << 26 {
        return Err("the picture is too large: take one of at most 8192 × 4096 points".into());
    }
    let light: Vec<f32> = (0..256)
        .map(|k| nurbix_mesh::look::light_of(f64::from(k) / 255.0) as f32)
        .collect();
    Ok(Env {
        size,
        rgb: (img.pixels())
            .map(|p| p.0.map(|c| light[usize::from(c)]))
            .collect(),
    })
}

/// A picture as a file, by the ending of its name: PNG, or JPEG.
pub fn picture_file(img: &nurbix_mesh::render::Image, path: &Path) -> Result<Vec<u8>, String> {
    let jpeg = path
        .extension()
        .is_some_and(|e| e.eq_ignore_ascii_case("jpg") || e.eq_ignore_ascii_case("jpeg"));
    if !jpeg {
        return Ok(nurbix_mesh::render::png(img));
    }
    if !img.alpha.is_empty() {
        return Err("a JPEG picture has no clear background: save it as PNG".into());
    }
    let mut out = std::io::Cursor::new(Vec::new());
    image::codecs::jpeg::JpegEncoder::new_with_quality(&mut out, 93)
        .encode(
            &img.rgb,
            img.width as u32,
            img.height as u32,
            image::ExtendedColorType::Rgb8,
        )
        .map_err(|e| e.to_string())?;
    Ok(out.into_inner())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn view() -> View {
        View {
            eye: Vec3::new(0.0, -100.0, 50.0),
            target: Vec3::ZERO,
            up: Vec3::new(0.0, 0.0, 1.0),
            fov_y: 0.5,
            width: 64,
            height: 48,
        }
    }

    #[test]
    fn a_setup_is_kept_and_what_is_wrong_in_it_is_set_right() {
        let mut s = Setup::default();
        for of in Studio::ALL {
            s.lit(of);
            let text = serde_json::to_string(&s).unwrap();
            assert_eq!(serde_json::from_str::<Setup>(&text).unwrap(), s);
            assert_eq!(s.sound(), s);
            assert!(s.settings(&view()).is_ok());
        }
        s.lit_by("/nowhere/sky.hdr".into());
        let text = serde_json::to_string(&s).unwrap();
        assert_eq!(serde_json::from_str::<Setup>(&text).unwrap(), s);
        assert!(s
            .settings(&view())
            .unwrap_err()
            .contains("/nowhere/sky.hdr"));
        // what an older or a newer program wrote
        let odd =
            r#"{"size":[100000,100000],"samples":0,"light":"Moonlight","sun":1e999,"blur":7}"#;
        if let Ok(s) = serde_json::from_str::<Setup>(odd) {
            let s = s.sound();
            assert!(s.size[0] * s.size[1] <= MOST && s.samples == 1 && s.blur == 1.0);
            assert!(s.sun.is_finite());
        }
        let odd = r#"{"size":[100000,1],"light":"Moonlight"}"#;
        let s = serde_json::from_str::<Setup>(odd).unwrap().sound();
        assert_eq!((s.size, s.light), ([8192, 16], Light::Of(Studio::Daylight)));
    }

    #[test]
    fn a_studio_goes_round_with_the_one_who_looks() {
        let mut s = Setup::default();
        s.lit(Studio::Softboxes);
        let one = s.settings(&view()).unwrap();
        assert!((one.turn + std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        assert_eq!(one.sun_power, 0.0);
        // the sky does not
        s.lit(Studio::Evening);
        let sky = s.settings(&view()).unwrap();
        assert!((sky.turn - 35f64.to_radians()).abs() < 1e-9);
        assert!((sky.sun.y.atan2(sky.sun.x) - sky.turn).abs() < 1e-9);
        assert!(sky.sun_power > 0.0 && sky.sun_color[2] < 0.5);
    }

    #[test]
    fn the_lens_is_set_to_the_point_given() {
        let s = Setup {
            blur: 0.5,
            ..Setup::default()
        };
        let far = Vec3::new(0.0, -100.0, 50.0).length();
        assert!((s.settings(&view()).unwrap().focus - far).abs() < 1e-9);
        let near = Setup {
            focus: Some([0.0, -50.0, 25.0]),
            ..s.clone()
        };
        let near = near.settings(&view()).unwrap();
        assert!((near.focus - 0.5 * far).abs() < 1e-9 && near.lens > 0.0);
        let behind = Setup {
            focus: Some([0.0, -900.0, 0.0]),
            ..s
        };
        assert!((behind.settings(&view()).unwrap().focus - far).abs() < 1e-9);
    }

    #[test]
    fn maps_are_read_from_files_of_either_kind() {
        let dir = std::env::temp_dir().join(format!("nurbix-light-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let e = Env::painted([16, 8], |d| [1.0 + d.z, 1.0, 20.0]);
        std::fs::write(dir.join("a.hdr"), e.write_hdr()).unwrap();
        let back = read_map(&dir.join("a.hdr")).unwrap();
        assert_eq!(back.size, [16, 8]);
        assert!((back.rgb[5][2] - 20.0).abs() < 0.2);
        let img = image::RgbImage::from_pixel(8, 4, image::Rgb([255, 0, 128]));
        img.save(dir.join("b.png")).unwrap();
        let back = read_map(&dir.join("b.png")).unwrap();
        assert!((back.rgb[0][0] - 1.0).abs() < 1e-6 && back.rgb[0][1] == 0.0);
        std::fs::write(dir.join("c.hdr"), b"hello").unwrap();
        assert!(read_map(&dir.join("c.hdr")).is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
