//! The sample projects built into the program (assets/samples, saved from the demo scenes with
//! NURBIX_SAVE): opened from the welcome card or File ▸ Open sample, each showing a part of
//! what Nurbix does. Opened samples have no file: saving asks where.

use super::NurbixApp;
use crate::i18n::{tf, tr};

/// (name, what it shows, the project).
pub const SAMPLES: &[(&str, &str, &str)] = &[
    (
        "Drilled block",
        "booleans: a block cut by cylinders and a sphere",
        include_str!("../../../../assets/samples/drilled-block.nbx"),
    ),
    (
        "Rounded box",
        "fillets and a chamfer, editable in the history",
        include_str!("../../../../assets/samples/rounded-box.nbx"),
    ),
    (
        "Spring",
        "a helix swept from a sketch",
        include_str!("../../../../assets/samples/spring.nbx"),
    ),
    (
        "Ribbed bracket",
        "sketch features: an L bracket with a rib",
        include_str!("../../../../assets/samples/ribbed-bracket.nbx"),
    ),
    (
        "Plastic case",
        "a shelled case with bosses and a lip",
        include_str!("../../../../assets/samples/plastic-case.nbx"),
    ),
    (
        "Sheet metal",
        "flanges bent from a sketch, and the flat pattern",
        include_str!("../../../../assets/samples/sheet-metal.nbx"),
    ),
    (
        "Assembly",
        "parts placed by mates",
        include_str!("../../../../assets/samples/assembly.nbx"),
    ),
    (
        "Hex bolt family",
        "one model and a table of its sizes, any of them for an assembly",
        include_str!("../../../../assets/samples/hex-bolt.nbx"),
    ),
    (
        "Computer mouse",
        "free-form surfaces, trimmed, blended with continuous curvature and knit into a solid",
        include_str!("../../../../assets/samples/mouse.nbx"),
    ),
];

impl NurbixApp {
    /// Open the `k`th sample in place of the model.
    pub(super) fn open_sample(&mut self, k: usize) {
        let Some(&(name, _, text)) = SAMPLES.get(k) else {
            return;
        };
        if self.load_project_text(text, None) {
            self.status = tf!("Sample opened: {}", tr(name));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_sample_opens_and_builds_without_a_failed_body() {
        for &(name, _, text) in SAMPLES {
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
        let text = SAMPLES.last().unwrap().2;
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
        for &(name, what, _) in SAMPLES {
            assert!(keys.contains(name), "{name}");
            assert!(keys.contains(what), "{what}");
        }
    }
}
