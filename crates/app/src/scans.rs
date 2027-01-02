//! Scans brought into the model: scanners' files read, cleaned, laid over one another and onto
//! a body, and made a mesh of. What is worked out of them is in `nurbix_mesh::scan`; here is
//! what the window (`app::scans`), the assistant and the command line have in common.

use nurbix_mesh::points;
pub use nurbix_mesh::scan::laid::{
    gather, joined, onto, sampled, surface, usual_detail, Laid, Make,
};
use nurbix_nurbs::work::checkpoint;
use std::path::Path;

/// The files scans are read from.
pub const FILES: [&str; 10] = [
    "e57", "ply", "pcd", "xyz", "asc", "txt", "pts", "ptx", "stl", "obj",
];

/// What the numbers of a file are, where it does not tell.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unit {
    Mm,
    Cm,
    M,
    Inch,
}

impl Unit {
    pub const ALL: [(Unit, &'static str); 4] = [
        (Unit::Mm, "mm"),
        (Unit::Cm, "cm"),
        (Unit::M, "m"),
        (Unit::Inch, "inch"),
    ];

    pub fn mm(self) -> f64 {
        match self {
            Unit::Mm => 1.0,
            Unit::Cm => 10.0,
            Unit::M => 1000.0,
            Unit::Inch => 25.4,
        }
    }

    pub fn named(name: &str) -> Option<Unit> {
        Unit::ALL.iter().find(|u| u.1 == name).map(|u| u.0)
    }
}

fn ending(path: &Path) -> String {
    let e = path
        .extension()
        .map(|e| e.to_string_lossy().to_ascii_lowercase());
    e.unwrap_or_default()
}

/// The scans in the file at `path`. Its numbers are taken for `unit`; without one for
/// millimetres, or for metres where the whole would be smaller than 3 mm.
pub fn read(path: &Path, unit: Option<Unit>) -> Result<Vec<Laid>, String> {
    let data = std::fs::read(path).map_err(|e| e.to_string())?;
    let ext = ending(path);
    let clouds = points::read_all(&data, &ext)?;
    drop(data);
    let tells = matches!(ext.as_str(), "e57" | "ptx");
    let stem = path.file_stem().map(|s| s.to_string_lossy().into_owned());
    let stem = stem.unwrap_or_default();
    let many = clouds.len() > 1;
    let mut out = Vec::new();
    for mut c in clouds {
        checkpoint();
        let unit = match (tells, unit) {
            (true, _) => None,
            (_, Some(u)) => Some(u),
            _ => {
                let size = c.mesh().bounds().map_or(0.0, |(lo, hi)| (hi - lo).length());
                Some(if size < 3.0 { Unit::M } else { Unit::Mm })
            }
        };
        if !c.triangles.is_empty() && c.normals.len() != c.points.len() {
            // (a mesh knows its outside)
            let mut m = c.mesh();
            m.compute_normals();
            c.normals = m.normals;
        }
        let mut scan = c.scan();
        if let Some(u) = unit.filter(|u| *u != Unit::Mm) {
            scan.points.iter_mut().for_each(|p| *p = *p * u.mm());
        }
        let name = match (many, c.name.is_empty()) {
            (true, false) => format!("{stem} {}", c.name),
            _ => stem.clone(),
        };
        out.push(Laid {
            unit: unit.map(Unit::mm),
            ..Laid::new(name, scan, c.eye.filter(|_| tells))
        });
    }
    Ok(out)
}

/// A part and scans of it made up, for the tests and the demo.
pub mod tests {
    use super::*;
    use nurbix_brep::primitives::{box_part, cylinder_part};
    use nurbix_brep::{boolean, Part, Xform};
    use nurbix_mesh::csg::BoolOp;
    use nurbix_mesh::scan::join::Place;
    use nurbix_mesh::scan::Scan;
    use nurbix_mesh::tree::Tree;
    use nurbix_nurbs::Vec3;

    /// A bearing block: a plate with a boss bored through and four screw holes, one corner cut
    /// off so that it lies one way only.
    pub fn block() -> Part {
        let at = |p: Part, x: f64, y: f64, z: f64| {
            p.transformed(&Xform::translation(Vec3::new(x, y, z)))
        };
        let mut out = box_part(90.0, 56.0, 14.0);
        let mut with = |tool: Part, op| {
            if let Ok(p) = boolean(&out, &tool, op) {
                out = p;
            }
        };
        with(
            at(cylinder_part(19.0, 40.0), 40.0, 28.0, 0.0),
            BoolOp::Union,
        );
        with(
            at(cylinder_part(11.0, 60.0), 40.0, 28.0, -10.0),
            BoolOp::Subtract,
        );
        for (x, y) in [(9.0, 9.0), (9.0, 47.0), (81.0, 9.0), (70.0, 47.0)] {
            with(at(cylinder_part(3.5, 30.0), x, y, -8.0), BoolOp::Subtract);
        }
        with(
            at(box_part(20.0, 20.0, 40.0), 78.0, 44.0, -10.0),
            BoolOp::Subtract,
        );
        out
    }

    /// Numbers that look thrown, the same each time.
    pub struct Dice(pub u64);

    impl Dice {
        pub fn next(&mut self) -> f64 {
            self.0 = (self.0.wrapping_mul(6364136223846793005)).wrapping_add(1442695040888963407);
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }

        pub fn bell(&mut self) -> f64 {
            let r = (-2.0 * self.next().max(1e-300).ln()).sqrt();
            r * (std::f64::consts::TAU * self.next()).cos()
        }
    }

    /// Scans of a part, each what is seen of it from one side, of `count` points at most with
    /// `noise`, lying as the scanner had them.
    pub fn views(part: &Part, count: usize, noise: f64) -> Vec<Laid> {
        let sides = [
            (0.8, 0.5, 0.6),
            (-0.8, 0.5, 0.6),
            (-0.1, -0.9, 0.6),
            (0.5, 0.7, -0.6),
        ];
        seen(part, count, noise, &sides)
    }

    fn seen(part: &Part, count: usize, noise: f64, sides: &[(f64, f64, f64)]) -> Vec<Laid> {
        let (mut mesh, _) =
            nurbix_brep::tessellate_part(part, &nurbix_brep::TessParams::for_part(part));
        let (lo, hi) = mesh.bounds().unwrap_or_default();
        let size = (hi - lo).length();
        mesh.weld(1e-7 * size);
        let tree = Tree::new(&mesh);
        let all = sampled(&mesh, 2 * count);
        let ways = all.normals.unwrap_or_default();
        let mut dice = Dice(5);
        (sides.iter().enumerate())
            .map(|(k, (x, y, z))| {
                let eye = Vec3::new(*x, *y, *z);
                let eye = eye * (1.0 / eye.length());
                let place = Place::turned(
                    0.3 + dice.next(),
                    [dice.next(), -dice.next(), dice.next()],
                    [0.0, 1.3 * size * (k as f64 - 1.5), 0.9 * size],
                );
                let place = if k == 0 {
                    Place {
                        t: Vec3::new(0.0, 0.0, 0.9 * size),
                        ..Place::default()
                    }
                } else {
                    place
                };
                let mut scan = Scan::default();
                for (p, n) in all.points.iter().zip(&ways) {
                    let from = *p + *n * (1e-5 * size);
                    if n.dot(eye) < 0.15 || tree.first(from, eye, 3.0 * size).is_some() {
                        continue;
                    }
                    scan.points
                        .push(place.point(*p + *n * (noise * dice.bell())));
                }
                let eye = place.point(eye * (50.0 * size));
                scan.turn_to(eye);
                Laid::new(
                    format!("{} {}", crate::i18n::tr("Scan"), k + 1),
                    scan,
                    Some(eye),
                )
            })
            .collect()
    }

    #[cfg(test)]
    fn off(part: &Part, points: &[Vec3]) -> (f64, f64) {
        let (d, _) = nurbix_brep::deviation::distances(part, points);
        let rms = (d.iter().map(|d| d * d).sum::<f64>() / d.len() as f64).sqrt();
        (rms, d.iter().map(|d| d.abs()).fold(0.0, f64::max))
    }

    #[test]
    fn views_of_a_part_are_laid_together_onto_it_and_made_a_mesh_of() {
        let part = block();
        let scans = views(&part, 60_000, 0.02);
        assert!(scans.iter().all(|s| s.told && s.scan.points.len() > 8000));
        let laid = gather(&scans);
        assert!(laid.iter().skip(1).all(|l| l.fit.is_some()));
        // (the first one stays where it is)
        assert_eq!(laid[0].place, Place::default());
        let (mut mesh, _) =
            nurbix_brep::tessellate_part(&part, &nurbix_brep::TessParams::for_part(&part));
        mesh.weld(1e-5);
        let on = onto(&laid, &sampled(&mesh, 100_000), false).unwrap();
        for l in &on {
            let (rms, _) = off(&part, &l.there().points);
            assert!(rms < 0.035, "{} lies off by {rms}", l.name);
        }
        let m = surface(&on, Make::default()).unwrap();
        assert!(m.is_closed());
        // (the holes were not seen all the way, and are filled there)
        let (mut d, _) = nurbix_brep::deviation::distances(&part, &m.vertices);
        d.iter_mut().for_each(|d| *d = d.abs());
        d.sort_by(f64::total_cmp);
        let most = d[d.len() * 8 / 10];
        assert!(most < 0.15, "{most}");
        let (want, got) = (mesh.signed_volume(), m.signed_volume());
        assert!((0.98..1.12).contains(&(got / want)), "{got} {want}");
    }

    #[test]
    fn a_scan_that_shares_too_little_with_the_others_is_not_laid_anywhere() {
        // (the last one sees the underside and two sides the first does not)
        let sides = [(0.9, 0.5, 0.9), (-0.8, 0.7, 0.35), (-0.3, -0.9, -0.55)];
        let laid = gather(&seen(&block(), 60_000, 0.02, &sides));
        assert!(laid[1].fit.is_some() && laid[2].fit.is_none());
        assert_eq!(laid[0].place, Place::default());
    }

    #[test]
    fn a_file_in_metres_or_inches_comes_in_at_its_size() {
        let dir = std::env::temp_dir().join(format!("nurbix-scan-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("ball.xyz");
        let text: String = (0..3000)
            .map(|k| {
                let z = 1.0 - 2.0 * (k as f64 + 0.5) / 3000.0;
                let (a, r) = (k as f64 * 2.399963, (1.0 - z * z).sqrt());
                format!(
                    "{} {} {}\n",
                    0.05 * r * a.cos(),
                    0.05 * r * a.sin(),
                    0.05 * z
                )
            })
            .collect();
        std::fs::write(&path, text).unwrap();
        let wide = |l: &[Laid]| {
            let (lo, hi) = l[0].there().bounds().unwrap();
            hi.x - lo.x
        };
        let l = read(&path, None).unwrap();
        assert_eq!(l[0].unit, Some(1000.0));
        assert!((wide(&l) - 100.0).abs() < 0.5);
        let l = read(&path, Some(Unit::Inch)).unwrap();
        assert!((wide(&l) - 2.54).abs() < 0.02);
        assert!((wide(&[l[0].in_unit(1000.0)]) - 100.0).abs() < 0.5);
        // (and a file of points opened as a model is a mesh)
        let got = crate::files::import_file(&path).unwrap();
        let crate::model::Geometry::Mesh(m) = &got.bodies[0].geom else {
            panic!()
        };
        let want = 4.0 / 3.0 * std::f64::consts::PI * 50f64.powi(3);
        assert!(
            (m.signed_volume() / want - 1.0).abs() < 0.01,
            "{}",
            m.signed_volume()
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
