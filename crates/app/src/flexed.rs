//! A body bent, twisted, tapered or drawn out over a stretch of its length, as a step of its
//! history (`nurbix_brep::flex`).

use nurbix_brep::flex::{flex, Flex, How};
use nurbix_brep::geom::Frame;
use nurbix_brep::Part;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    Bend,
    Twist,
    Taper,
    Stretch,
}

pub const KINDS: [Kind; 4] = [Kind::Bend, Kind::Twist, Kind::Taper, Kind::Stretch];

impl Kind {
    pub fn label(self) -> &'static str {
        match self {
            Kind::Bend => "Bend",
            Kind::Twist => "Twist",
            Kind::Taper => "Taper",
            Kind::Stretch => "Stretch",
        }
    }

    /// What its amount is called: degrees, the far end's factor, the stretch's new length.
    pub fn amount(self) -> &'static str {
        match self {
            Kind::Bend | Kind::Twist => "Angle (°)",
            Kind::Taper => "Factor",
            Kind::Stretch => "New length",
        }
    }
}

/// The step, in the body's own coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Flexed {
    pub kind: Kind,
    /// A point of the line that keeps its length in a bend, or that a twist or a taper is about.
    pub about: [f64; 3],
    /// The way of the body's length; what lies before the stretch stays.
    pub along: [f64; 3],
    /// The way a bend goes, square to `along`.
    pub towards: [f64; 3],
    /// How far from `about` the stretch begins, and its length.
    pub start: f64,
    pub length: f64,
    pub amount: f64,
}

fn v(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

impl Flexed {
    pub fn how(&self) -> Result<Flex, String> {
        let (along, to) = (v(self.along), v(self.towards));
        let across = to.cross(along);
        let sound = [self.start, self.length, self.amount]
            .iter()
            .all(|x| x.is_finite());
        if !sound || across.length() < 1e-6 * to.length() * along.length() || along.length() == 0.0
        {
            return Err("the way it bends must be square to its length".into());
        }
        let z = along * (1.0 / along.length());
        Ok(Flex {
            frame: Frame::new(v(self.about) + z * self.start, z, across),
            length: self.length,
            how: match self.kind {
                Kind::Bend => How::Bend(self.amount.to_radians()),
                Kind::Twist => How::Twist(self.amount.to_radians()),
                Kind::Taper => How::Taper(self.amount),
                Kind::Stretch => How::Draw(self.amount / self.length),
            },
        })
    }

    pub fn apply(&self, part: &Part) -> Result<Part, String> {
        flex(part, &self.how()?).map_err(|e| e.to_string())
    }

    /// Triangles moved as they are, those that would lie too far off cut finer first.
    pub fn mesh(&self, mesh: &TriMesh) -> Result<TriMesh, String> {
        let how = self.how()?;
        let (lo, hi) = mesh.bounds().ok_or("the body is empty")?;
        let far = 2e-4 * (hi - lo).length();
        let to = |p: Vec3| how.point(p);
        let mut mesh = mesh
            .finer(|a, b| (to((a + b) * 0.5) - (to(a) + to(b)) * 0.5).length() > far)
            .ok_or("the mesh would get too fine")?;
        for p in &mut mesh.vertices {
            *p = to(*p);
        }
        mesh.compute_normals();
        Ok(mesh)
    }

    pub fn values_mut(&mut self) -> Vec<(&'static str, &mut f64)> {
        vec![
            (self.kind.amount(), &mut self.amount),
            ("Start", &mut self.start),
            ("Length", &mut self.length),
        ]
    }

    pub fn describe(&self) -> String {
        let k = |x: f64| (x * 100.0).round() / 100.0;
        let name = self.kind.label();
        match self.kind {
            Kind::Bend | Kind::Twist => format!("{name} {}°", k(self.amount)),
            Kind::Taper => format!("{name} × {}", k(self.amount)),
            Kind::Stretch => format!("{name} {} → {}", k(self.length), k(self.amount)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{build, history, round_sizes_mut, FaceEdit, Geometry, Operand};
    use std::sync::Arc;

    fn bar(kind: Kind, amount: f64) -> Geometry {
        Geometry::FaceEdit {
            base: Arc::new(Operand {
                geom: Geometry::Box {
                    sx: 10.0,
                    sy: 6.0,
                    sz: 100.0,
                },
                xf: nurbix_brep::Xform::IDENTITY,
            }),
            edit: FaceEdit::Flex(Flexed {
                kind,
                about: [5.0, 3.0, 0.0],
                along: [0.0, 0.0, 1.0],
                towards: [0.0, 1.0, 0.0],
                start: 20.0,
                length: 50.0,
                amount,
            }),
        }
    }

    #[test]
    fn a_bar_flexes_as_a_step_of_its_history() {
        for (kind, amount, told, volume) in [
            (Kind::Bend, 90.0, "Bend 90°", 6000.0),
            (Kind::Twist, 45.0, "Twist 45°", 6000.0),
            (
                Kind::Taper,
                0.5,
                "Taper × 0.5",
                60.0 * (20.0 + 50.0 * 1.75 / 3.0 + 7.5),
            ),
            (Kind::Stretch, 80.0, "Stretch 50 → 80", 60.0 * 130.0),
        ] {
            let g = bar(kind, amount);
            let made = build(&g);
            assert!(made.error.is_none(), "{:?}", made.error);
            assert!(
                (made.volume - volume).abs() < 1e-3 * volume,
                "{kind:?} {}",
                made.volume
            );
            assert_eq!(history(&g).last().unwrap(), told);
        }
        // its values are changed by name, by a parameter too
        let mut g = bar(Kind::Stretch, 80.0);
        let names: Vec<_> = round_sizes_mut(&mut g).iter().map(|s| s.0).collect();
        assert_eq!(names, ["Stretched length", "Flex start", "Flex length"]);
        *crate::params::value_mut(&mut g, "New length").unwrap() = 100.0;
        assert!((build(&g).volume - 9000.0).abs() < 1.0);
        let said = build(&bar(Kind::Taper, 0.0)).error.unwrap();
        assert!(said.contains("more than 0"), "{said}");
    }

    #[test]
    fn a_mesh_is_cut_finer_where_it_bends() {
        let part = nurbix_brep::primitives::box_part(10.0, 6.0, 100.0);
        let fine = nurbix_brep::TessParams::for_part(&part);
        let (mut mesh, _) = nurbix_brep::tessellate_part(&part, &fine);
        mesh.weld(1e-9);
        let Geometry::FaceEdit {
            edit: FaceEdit::Flex(how),
            ..
        } = bar(Kind::Bend, 90.0)
        else {
            unreachable!()
        };
        let bent = how.mesh(&mesh).unwrap();
        assert!(bent.is_watertight());
        assert!(
            (bent.signed_volume() - 6000.0).abs() < 10.0,
            "{}",
            bent.signed_volume()
        );
    }
}
