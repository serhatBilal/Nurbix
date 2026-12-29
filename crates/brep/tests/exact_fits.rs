//! Booleans of solids that fit each other exactly, as people draw them: flush, tangent, one in
//! the other's corner, of one radius and on one axis, touching along an edge or in a point. Each
//! pair is joined, cut and crossed, against the volume it must have by its formula; a cut that
//! would leave a wall of no thickness has to say so.

use nurbix_brep::primitives::{box_part, cone_part, cylinder_part, sphere_part, torus_part};
use nurbix_brep::profile::Profile;
use nurbix_brep::{boolean, extrude, fillet_edges, tessellate_part, BoolError, Frame, Part};
use nurbix_brep::{TessParams, Xform};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::f64::consts::PI;

fn at(p: Part, x: f64, y: f64, z: f64) -> Part {
    p.transformed(&Xform::translation(Vec3::new(x, y, z)))
}

/// A box of the size `w`, `d`, `h` with its corner at `x`, `y`, `z`.
fn b(x: f64, y: f64, z: f64, w: f64, d: f64, h: f64) -> Part {
    at(box_part(w, d, h), x, y, z)
}

/// A cylinder standing on `x`, `y`, `z`.
fn c(x: f64, y: f64, z: f64, r: f64, h: f64) -> Part {
    at(cylinder_part(r, h), x, y, z)
}

/// A cylinder that lies along x, from `x`, `y`, `z` on.
fn lying(r: f64, h: f64, x: f64, y: f64, z: f64) -> Part {
    let start = Vec3::new(x, y, z);
    let w = Frame::new(start, Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0));
    extrude(&Profile::circle([0.0, 0.0], r), &w, h).unwrap()
}

fn made(p: &Part, q: &Part, op: BoolOp) -> Part {
    boolean(p, q, op).unwrap()
}

/// The volume by fine triangles, and whether they close (an edge that two pieces of a solid
/// share is walked twice each way).
fn volume(p: &Part) -> (f64, bool) {
    let fine = TessParams {
        deflection: 1e-3,
        max_angle: 0.04,
        refine: true,
    };
    let (mut m, told) = tessellate_part(p, &fine);
    m.weld(1e-6);
    let mut walked = std::collections::HashMap::new();
    for t in &m.triangles {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            *walked.entry((a.min(b), a.max(b))).or_insert(0) += if a < b { 1 } else { -1 };
        }
    }
    let closed = told.failed_faces == 0 && walked.values().all(|&n| n == 0);
    (m.signed_volume(), closed)
}

/// The pairs, with the volumes of the first, of the second and of what they have in common.
fn pairs() -> Vec<(&'static str, Part, Part, [f64; 3])> {
    let block = b(0.0, 0.0, 0.0, 20.0, 14.0, 10.0);
    let vb = 2800.0;
    let soft = {
        let all = block.edges();
        let upright = |k: &usize| {
            let d = all[*k].end - all[*k].start;
            d.x.abs() + d.y.abs() < 1e-9
        };
        let edges: Vec<usize> = (0..all.len()).filter(upright).collect();
        fillet_edges(&block, &edges, 3.0).unwrap()
    };
    let vs = vb - (4.0 - PI) * 9.0 * 10.0;
    vec![
        (
            "boxes face to face",
            block.clone(),
            b(20.0, 0.0, 0.0, 5.0, 14.0, 10.0),
            [vb, 700.0, 0.0],
        ),
        (
            "box on a corner of the top",
            block.clone(),
            b(0.0, 0.0, 10.0, 8.0, 6.0, 4.0),
            [vb, 192.0, 0.0],
        ),
        (
            "box in a corner",
            block.clone(),
            b(0.0, 0.0, 6.0, 8.0, 6.0, 4.0),
            [vb, 192.0, 192.0],
        ),
        (
            "box right through, flush both sides",
            block.clone(),
            b(6.0, 0.0, 0.0, 4.0, 14.0, 10.0),
            [vb, 560.0, 560.0],
        ),
        (
            "box out of the corner, flush",
            block.clone(),
            b(12.0, 6.0, 0.0, 12.0, 8.0, 10.0),
            [vb, 960.0, 640.0],
        ),
        (
            "the same box",
            block.clone(),
            b(0.0, 0.0, 0.0, 20.0, 14.0, 10.0),
            [vb, vb, vb],
        ),
        (
            "box as wide, higher",
            block.clone(),
            b(0.0, 0.0, 5.0, 20.0, 14.0, 10.0),
            [vb, vb, vb / 2.0],
        ),
        (
            "boxes edge to edge",
            block.clone(),
            b(20.0, 14.0, 0.0, 5.0, 5.0, 10.0),
            [vb, 250.0, 0.0],
        ),
        (
            "boxes corner to corner",
            block.clone(),
            b(20.0, 14.0, 10.0, 5.0, 5.0, 5.0),
            [vb, 125.0, 0.0],
        ),
        (
            "post on the top, tangent to a side",
            block.clone(),
            c(3.0, 7.0, 10.0, 3.0, 5.0),
            [vb, 45.0 * PI, 0.0],
        ),
        (
            "hole tangent to a side",
            block.clone(),
            c(3.0, 7.0, 0.0, 3.0, 10.0),
            [vb, 90.0 * PI, 90.0 * PI],
        ),
        (
            "blind hole tangent to a side",
            block.clone(),
            c(3.0, 7.0, 5.0, 3.0, 5.0),
            [vb, 45.0 * PI, 45.0 * PI],
        ),
        (
            "hole tangent to two sides",
            block.clone(),
            c(3.0, 3.0, 0.0, 3.0, 10.0),
            [vb, 90.0 * PI, 90.0 * PI],
        ),
        (
            "half a hole on an edge",
            block.clone(),
            c(0.0, 7.0, 0.0, 3.0, 10.0),
            [vb, 90.0 * PI, 45.0 * PI],
        ),
        (
            "quarter on a corner edge",
            block.clone(),
            c(0.0, 0.0, 0.0, 3.0, 10.0),
            [vb, 90.0 * PI, 22.5 * PI],
        ),
        (
            "cylinder as wide as the block",
            block.clone(),
            c(7.0, 7.0, 0.0, 7.0, 10.0),
            [vb, 490.0 * PI, 490.0 * PI],
        ),
        (
            "cylinder as wide, on the top",
            block.clone(),
            c(7.0, 7.0, 10.0, 7.0, 5.0),
            [vb, 245.0 * PI, 0.0],
        ),
        (
            "cylinder in a rounded corner",
            soft.clone(),
            c(3.0, 3.0, 0.0, 3.0, 10.0),
            [vs, 90.0 * PI, 90.0 * PI],
        ),
        (
            "cylinder on a rounded corner",
            soft.clone(),
            c(3.0, 3.0, 10.0, 3.0, 5.0),
            [vs, 45.0 * PI, 0.0],
        ),
        (
            "cylinder up through a rounded corner",
            soft.clone(),
            c(3.0, 3.0, 0.0, 3.0, 15.0),
            [vs, 135.0 * PI, 90.0 * PI],
        ),
        (
            "pin in its hole",
            made(&block, &c(10.0, 7.0, 0.0, 3.0, 10.0), BoolOp::Subtract),
            c(10.0, 7.0, 0.0, 3.0, 10.0),
            [vb - 90.0 * PI, 90.0 * PI, 0.0],
        ),
        (
            "longer pin in its hole",
            made(&block, &c(10.0, 7.0, 0.0, 3.0, 10.0), BoolOp::Subtract),
            c(10.0, 7.0, -2.0, 3.0, 15.0),
            [vb - 90.0 * PI, 135.0 * PI, 0.0],
        ),
        (
            "cylinders end to end",
            c(0.0, 0.0, 0.0, 4.0, 10.0),
            c(0.0, 0.0, 10.0, 4.0, 5.0),
            [160.0 * PI, 80.0 * PI, 0.0],
        ),
        (
            "cylinders one in the other",
            c(0.0, 0.0, 0.0, 4.0, 10.0),
            c(0.0, 0.0, 5.0, 4.0, 10.0),
            [160.0 * PI, 160.0 * PI, 80.0 * PI],
        ),
        (
            "cylinders side by side, touching",
            c(0.0, 0.0, 0.0, 4.0, 10.0),
            c(7.0, 0.0, 0.0, 3.0, 10.0),
            [160.0 * PI, 90.0 * PI, 0.0],
        ),
        (
            "cylinder inside, touching",
            c(0.0, 0.0, 0.0, 4.0, 10.0),
            c(1.0, 0.0, 0.0, 3.0, 10.0),
            [160.0 * PI, 90.0 * PI, 90.0 * PI],
        ),
        (
            "cylinder inside, touching, blind",
            c(0.0, 0.0, 0.0, 4.0, 10.0),
            c(1.0, 0.0, 4.0, 3.0, 6.0),
            [160.0 * PI, 54.0 * PI, 54.0 * PI],
        ),
        (
            "crossed cylinders of one radius",
            lying(3.0, 20.0, -10.0, 0.0, 0.0),
            c(0.0, 0.0, -10.0, 3.0, 20.0),
            [180.0 * PI, 180.0 * PI, 16.0 * 27.0 / 3.0],
        ),
        (
            "cylinders of one radius in a tee",
            lying(3.0, 20.0, -10.0, 0.0, 0.0),
            c(0.0, 0.0, 0.0, 3.0, 10.0),
            [180.0 * PI, 90.0 * PI, 72.0],
        ),
        (
            "lying cylinder tangent to the top from below",
            block.clone(),
            lying(3.0, 20.0, 0.0, 7.0, 7.0),
            [vb, 180.0 * PI, 180.0 * PI],
        ),
        (
            "lying cylinder half in the top",
            block.clone(),
            lying(3.0, 20.0, 0.0, 7.0, 10.0),
            [vb, 180.0 * PI, 90.0 * PI],
        ),
        (
            "lying cylinder on the top",
            block.clone(),
            lying(3.0, 20.0, 0.0, 7.0, 13.0),
            [vb, 180.0 * PI, 0.0],
        ),
        (
            "ball as wide as the block",
            block.clone(),
            at(sphere_part(5.0), 10.0, 7.0, 5.0),
            [vb, 500.0 / 3.0 * PI, 500.0 / 3.0 * PI],
        ),
        (
            "ball half in the top",
            block.clone(),
            at(sphere_part(4.0), 10.0, 7.0, 10.0),
            [vb, 256.0 / 3.0 * PI, 128.0 / 3.0 * PI],
        ),
        (
            "ball on a corner",
            block.clone(),
            at(sphere_part(4.0), 0.0, 0.0, 10.0),
            [vb, 256.0 / 3.0 * PI, 256.0 / 24.0 * PI],
        ),
        (
            "ball on a pin's end",
            c(0.0, 0.0, 0.0, 4.0, 10.0),
            at(sphere_part(4.0), 0.0, 0.0, 10.0),
            [160.0 * PI, 256.0 / 3.0 * PI, 128.0 / 3.0 * PI],
        ),
        (
            "ball in the round end of a pin's hole",
            block.clone(),
            made(
                &c(10.0, 7.0, 5.0, 3.0, 5.0),
                &at(sphere_part(3.0), 10.0, 7.0, 5.0),
                BoolOp::Union,
            ),
            [vb, 45.0 * PI + 18.0 * PI, 63.0 * PI],
        ),
        (
            "cone point down on the top",
            block.clone(),
            at(cone_part(3.0, 5.0), 10.0, 7.0, 10.0),
            [vb, 15.0 * PI, 0.0],
        ),
        (
            "cone inside, on the floor",
            block.clone(),
            at(cone_part(3.0, 10.0), 10.0, 7.0, 0.0),
            [vb, 30.0 * PI, 30.0 * PI],
        ),
        (
            "ring half in the top",
            block.clone(),
            at(torus_part(5.0, 2.0), 10.0, 7.0, 10.0),
            [vb, 40.0 * PI * PI, 20.0 * PI * PI],
        ),
        (
            "ring about a pin, touching",
            c(0.0, 0.0, -10.0, 3.0, 20.0),
            torus_part(5.0, 2.0),
            [180.0 * PI, 40.0 * PI * PI, 0.0],
        ),
        (
            "hole touching a hole",
            made(&block, &c(5.0, 7.0, 0.0, 3.0, 10.0), BoolOp::Subtract),
            c(10.0, 7.0, 0.0, 2.0, 10.0),
            [vb - 90.0 * PI, 40.0 * PI, 40.0 * PI],
        ),
        (
            "slot touching a hole",
            made(&block, &c(5.0, 7.0, 0.0, 3.0, 10.0), BoolOp::Subtract),
            b(8.0, 2.0, 0.0, 4.0, 10.0, 10.0),
            [vb - 90.0 * PI, 400.0, 400.0],
        ),
        (
            "lying hole touching the floor of a pocket",
            made(&block, &b(4.0, 4.0, 7.0, 10.0, 6.0, 3.0), BoolOp::Subtract),
            lying(2.0, 20.0, 0.0, 7.0, 5.0),
            [vb - 180.0, 80.0 * PI, 80.0 * PI],
        ),
        (
            "posts touching, on a foot",
            made(&block, &c(5.0, 7.0, 10.0, 3.0, 5.0), BoolOp::Union),
            c(10.0, 7.0, 5.0, 2.0, 10.0),
            [vb + 45.0 * PI, 40.0 * PI, 20.0 * PI],
        ),
        (
            "ring half in a pin",
            c(0.0, 0.0, -10.0, 5.0, 20.0),
            torus_part(5.0, 2.0),
            [
                500.0 * PI,
                40.0 * PI * PI,
                2.0 * PI * PI * 4.0 / 2.0 * (5.0 - 8.0 / (3.0 * PI)),
            ],
        ),
    ]
}

/// The cuts that leave a wall of no thickness along a line.
const THIN: [&str; 5] = [
    "hole tangent to a side",
    "blind hole tangent to a side",
    "hole tangent to two sides",
    "cylinder as wide as the block",
    "cylinder inside, touching",
];

#[test]
fn solids_that_fit_exactly_are_joined_cut_and_crossed() {
    let all = pairs();
    let wrong: Vec<String> = all
        .par_iter()
        .flat_map(|(name, p, q, [a, b, both])| {
            [
                (BoolOp::Union, a + b - both),
                (BoolOp::Subtract, a - both),
                (BoolOp::Intersect, *both),
            ]
            .into_par_iter()
            .filter_map(move |(op, want)| {
                let thin = op == BoolOp::Subtract && THIN.contains(name);
                let told = match boolean(p, q, op) {
                    Err(BoolError::NoThickness) if thin => return None,
                    Err(BoolError::EmptyResult) if want < 1e-6 => return None,
                    Err(e) => format!("{e:?}"),
                    Ok(_) if thin => "made, with no thickness".into(),
                    Ok(r) => match volume(&r) {
                        (v, true) if (v - want).abs() < 1e-3 * want => return None,
                        (v, closed) => format!("volume {v} for {want}, closed: {closed}"),
                    },
                };
                Some(format!("{name}, {op:?}: {told}"))
            })
        })
        .collect();
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// Only a contact leaves no thickness: a hole a little way in from the side is made, and so is
/// one that breaks out of it.
#[test]
fn a_hole_beside_a_side_is_made() {
    let block = b(0.0, 0.0, 0.0, 20.0, 14.0, 10.0);
    for x in [2.99, 3.01] {
        let r = boolean(&block, &c(x, 7.0, 0.0, 3.0, 10.0), BoolOp::Subtract).unwrap();
        assert!(volume(&r).1, "a hole at {x}");
    }
}
