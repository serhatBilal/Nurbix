//! Booleans whose cut goes through the tip of a cone: the curve turns a corner there.

use nurbix_brep::primitives::{box_part, cone_part, cylinder_part, sphere_part};
use nurbix_brep::{boolean, tessellate_part, Part, TessParams, Xform};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;

/// The farthest the edges of `p` lie from the surfaces of the faces they border.
fn worst_edge(p: &Part) -> f64 {
    let mut worst: f64 = 0.0;
    for f in &p.faces {
        for c in f.loops.iter().flat_map(|l| &l.coedges) {
            let (a, b) = c.edge.range();
            for k in 0..=64 {
                let q = c.edge.curve.point(a + (b - a) * k as f64 / 64.0);
                let (u, v) = f.surface.inverse(q, None);
                worst = worst.max((f.surface.point(u, v) - q).length());
            }
        }
    }
    worst
}

fn volume(p: &Part) -> f64 {
    let params = TessParams {
        deflection: 2e-3,
        max_angle: 0.05,
        refine: true,
    };
    let (mut mesh, rep) = tessellate_part(p, &params);
    assert_eq!(rep.failed_faces, 0);
    mesh.weld(1e-6);
    assert!(mesh.is_watertight());
    mesh.signed_volume()
}

#[test]
fn a_cut_through_a_cones_tip_follows_both_surfaces() {
    let at =
        |p: Part, x: f64, y: f64, z: f64| p.transformed(&Xform::translation(Vec3::new(x, y, z)));
    let cone = cone_part(3.0, 9.0);
    // the tip lies on the wall of the cylinder, on the ball, and just beside them
    let others = [
        ("cylinder", at(cylinder_part(5.0, 15.0), -3.0, 4.0, -2.0)),
        (
            "wide cylinder",
            at(cylinder_part(13.0, 20.0), 5.0, 12.0, -5.0),
        ),
        ("ball", at(sphere_part(7.0), 2.0, 3.0, 3.0)),
        (
            "cylinder beside",
            at(cylinder_part(5.0, 15.0), -3.0, 4.01, -2.0),
        ),
        (
            "cylinder past",
            at(cylinder_part(5.0, 15.0), -3.0, 3.99, -2.0),
        ),
    ];
    for (name, other) in &others {
        let made = |op: BoolOp, a: &Part, b: &Part| {
            let p = boolean(a, b, op).unwrap_or_else(|e| panic!("{name} {op:?}: {e:?}"));
            assert!(p.faces.len() < 12, "{name} {op:?}: {} faces", p.faces.len());
            let off = worst_edge(&p);
            assert!(off < 1e-4, "{name} {op:?}: an edge {off} off its faces");
            volume(&p)
        };
        let (a, b) = (volume(&cone), volume(other));
        let both = made(BoolOp::Intersect, &cone, other);
        let either = made(BoolOp::Union, &cone, other);
        let one = made(BoolOp::Subtract, &cone, other);
        let rest = made(BoolOp::Subtract, other, &cone);
        for (got, want) in [(either, a + b - both), (one, a - both), (rest, b - both)] {
            assert!((got - want).abs() < 2e-3 * a, "{name}: {got}, not {want}");
        }
    }
}

#[test]
fn a_tip_left_over_a_hole_through_the_cone_is_a_piece_of_its_own() {
    let at =
        |p: Part, x: f64, y: f64, z: f64| p.transformed(&Xform::translation(Vec3::new(x, y, z)));
    // the hole takes the cone's middle away and ends below its tip
    let cone = cone_part(6.0, 16.0);
    let hole = at(cylinder_part(3.5, 12.0), -1.0, 0.0, -1.0);
    let across = at(box_part(1.0, 1.0, 9.0), -0.5, -0.5, 9.0);
    let rest = boolean(&cone, &hole, BoolOp::Subtract).expect("cut");
    assert_eq!(rest.faces.len(), 5);
    assert!(worst_edge(&rest) < 1e-4);
    let both = boolean(&cone, &hole, BoolOp::Intersect).expect("common");
    assert_eq!(both.faces.len(), 4);
    let (a, b, c) = (volume(&cone), volume(&rest), volume(&both));
    assert!((a - b - c).abs() < 2e-3 * a, "{a}, not {b} and {c}");
    // and the tip with a hole through it from side to side
    let slot = at(box_part(9.0, 0.6, 0.6), -4.5, -0.3, 12.5);
    let slotted = boolean(&rest, &slot, BoolOp::Subtract).expect("slot");
    let less = volume(&boolean(&rest, &slot, BoolOp::Intersect).expect("in the slot"));
    assert!(slotted.faces.len() < 12, "{} faces", slotted.faces.len());
    let got = volume(&slotted);
    assert!(
        (b - got - less).abs() < 2e-3 * a,
        "{got}, not {b} less {less}"
    );
    // and the solid all in one piece again
    let whole = boolean(&rest, &across, BoolOp::Union).expect("joined");
    assert!(worst_edge(&whole) < 1e-4);
}
