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
                assert!(
                    !built.mesh.triangles.is_empty() || !b.visible,
                    "{name}: {} empty",
                    b.name
                );
            }
        }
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
