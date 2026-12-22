//! Slender bodies through each other: every curve they meet in is found, however far apart the
//! points are at which the long one is looked at.

use nurbix_brep::primitives::cylinder_part_in;
use nurbix_brep::{boolean, extrude, ssi, Frame, Part, Profile};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;

fn pin(from: f64, length: f64, r: f64) -> Part {
    let f = Frame::new(
        Vec3::new(0.0, 0.0, from),
        Vec3::new(0.0, 0.0, 1.0),
        Vec3::new(1.0, 0.0, 0.0),
    );
    extrude(&Profile::circle([100.0, 0.0], r), &f, length).unwrap()
}

fn rod(r: f64) -> Part {
    let f = Frame::new(
        Vec3::new(-500.0, 0.0, 0.0),
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    );
    cylinder_part_in(f, r, 1000.0)
}

#[test]
fn a_long_pin_meets_a_rod_in_two_rings_wherever_it_starts() {
    let rod = rod(10.0);
    for length in [300.0, 756.0, 2500.0] {
        for k in 0..12 {
            let from = -40.0 - (length - 90.0) * k as f64 / 11.0;
            let mut at: Vec<f64> = ssi::intersect_parts(&pin(from, length, 4.0), &rod, 0.01)
                .iter()
                .map(|c| {
                    assert!(c.curve.closed);
                    c.curve.points[0].z.signum()
                })
                .collect();
            at.sort_by(f64::total_cmp);
            assert_eq!(at, [-1.0, 1.0], "from {from}, {length} long");
        }
    }
}

#[test]
fn a_long_pin_is_cut_in_two_by_a_rod() {
    let rod = rod(10.0);
    for (from, length) in [(-716.0, 756.0), (-1460.0, 1500.0), (-40.0, 756.0)] {
        let cut = boolean(&pin(from, length, 4.0), &rod, BoolOp::Subtract).unwrap();
        // two pieces, each a wall and two ends
        assert_eq!(cut.faces.len(), 6, "from {from}, {length} long");
        let both = boolean(&pin(from, length, 4.0), &rod, BoolOp::Intersect).unwrap();
        let (lo, hi) = both.bounds().unwrap();
        assert!(lo.z > -10.1 && hi.z < 10.1);
    }
}
