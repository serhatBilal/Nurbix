//! The sample projects built into the program (assets/samples; most saved from the demo scenes
//! with NURBIX_SAVE, the gear reducer made through the tools for assistants): opened from the welcome card or File ▸ Open sample, each showing a part of
//! what Nurbix does. Opened samples have no file: saving asks where.

use super::NurbixApp;
use crate::i18n::{tf, tr};

/// A project built into the program.
pub struct Sample {
    pub name: &'static str,
    /// What it shows.
    pub what: &'static str,
    /// Its file's name.
    pub file: &'static str,
    pub text: &'static str,
    /// A small picture of it (JPEG).
    pub picture: &'static [u8],
}

macro_rules! sample {
    ($file:literal, $name:literal, $what:literal) => {
        Sample {
            name: $name,
            what: $what,
            file: $file,
            text: include_str!(concat!("../../../../assets/samples/", $file, ".nbx")),
            picture: include_bytes!(concat!("../../../../assets/samples/", $file, ".jpg")),
        }
    };
}

pub const SAMPLES: &[Sample] = &[
    sample!(
        "gear-reducer",
        "Gear reducer",
        "a whole machine: gears, shafts, bearings and housing, its motion, strength, tolerances, machining and drawings"
    ),
    sample!(
        "drilled-block",
        "Drilled block",
        "booleans: a block cut by cylinders and a sphere"
    ),
    sample!(
        "rounded-box",
        "Rounded box",
        "fillets and a chamfer, editable in the history"
    ),
    sample!(
        "spring",
        "Spring",
        "a helix swept from a sketch"
    ),
    sample!(
        "ribbed-bracket",
        "Ribbed bracket",
        "sketch features: an L bracket with a rib"
    ),
    sample!(
        "plastic-case",
        "Plastic case",
        "a shelled case with bosses and a lip"
    ),
    sample!(
        "sheet-metal",
        "Sheet metal",
        "flanges bent from a sketch, and the flat pattern"
    ),
    sample!(
        "assembly",
        "Assembly",
        "parts placed by mates"
    ),
    sample!(
        "hex-bolt",
        "Hex bolt family",
        "one model and a table of its sizes, any of them for an assembly"
    ),
    sample!(
        "mouse",
        "Computer mouse",
        "free-form surfaces, trimmed, blended with continuous curvature and knit into a solid"
    ),
];

/// The place of the sample `file`.
pub fn sample(file: &str) -> Option<usize> {
    SAMPLES.iter().position(|s| s.file == file)
}

impl NurbixApp {
    /// Open the `k`th sample in place of the model.
    pub(super) fn open_sample(&mut self, k: usize) {
        let Some(s) = SAMPLES.get(k) else {
            return;
        };
        if self.load_project_text(s.text, None) {
            self.status = tf!("Sample opened: {}", tr(s.name));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_sample_opens_and_builds_without_a_failed_body() {
        for &Sample { name, text, .. } in SAMPLES {
            let (bodies, _) =
                crate::doc::load_project(text, 1).unwrap_or_else(|e| panic!("{name}: {e}"));
            assert!(!bodies.is_empty(), "{name}");
            let mut cache = crate::model::BuiltCache::default();
            crate::model::refresh_cache(&bodies, &mut cache);
            for b in &bodies {
                let built = cache
                    .get(b.id)
                    .unwrap_or_else(|| panic!("{name}: {} not built", b.name));
                assert!(
                    built.error.is_none(),
                    "{name}: {}: {:?}",
                    b.name,
                    built.error
                );
                assert!(!built.is_empty() || !b.visible, "{name}: {} empty", b.name);
            }
        }
    }

    /// Free-form work from its curves to a solid: closed, its faces running on into each other
    /// with one curvature, through the points it was drawn by.
    #[test]
    fn the_mouse_is_a_solid_of_continuous_curvature_through_its_points() {
        let text = SAMPLES[sample("mouse").unwrap()].text;
        let (bodies, _) = crate::doc::load_project(text, 1).unwrap();
        let mouse = bodies.iter().find(|b| b.name == "Mouse").unwrap();
        let part = mouse.geom.part().unwrap();
        assert!(!part.is_sheet());
        let joins = nurbix_brep::continuity::joins(&part, 30.0);
        assert!(joins.len() >= 8, "{}", joins.len());
        for (e, j) in &joins {
            let two = nurbix_brep::continuity::Continuity::G2;
            assert!(j.report.within(two, 1e-6), "edge {e}: {:?}", j.report);
        }
        // the points of its back that lie on the cap, and of its outline
        let mut points = Vec::new();
        for (name, up) in [("Top 3", 0.0), ("Top 4", 0.0), ("Outline", 1.5)] {
            let curve = bodies.iter().find(|b| b.name == name).unwrap();
            let e = curve.geom.part().unwrap().wires[0].clone();
            let (a, b) = e.range();
            for k in 0..=40 {
                let mut p = e.curve.point(a + (b - a) * k as f64 / 40.0);
                p.z += up;
                if up > 0.0 || p.x.abs() < 15.0 {
                    points.push(p);
                }
            }
        }
        assert!(points.len() > 60);
        let (off, _) = nurbix_brep::deviation::distances(&part, &points);
        let most = off.iter().fold(0.0f64, |m, d| m.max(d.abs()));
        assert!(most < 1e-3, "{most}");
    }

    #[test]
    fn every_sample_has_its_turkish() {
        let keys: std::collections::HashSet<&str> =
            crate::i18n::turkish::PAIRS.iter().map(|p| p.0).collect();
        for s in SAMPLES {
            assert!(keys.contains(s.name), "{}", s.name);
            assert!(keys.contains(s.what), "{}", s.what);
            // (and a picture the welcome card can show)
            let p = image::load_from_memory(s.picture).unwrap();
            assert_eq!((p.width(), p.height()), (288, 180), "{}", s.name);
        }
    }
}
