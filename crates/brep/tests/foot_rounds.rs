//! The foot of a boss or a blade rounded all round its corners: the rounds meet in mitres on
//! each other's surfaces, whatever the faces are, one face for each edge.

use nurbix_brep::primitives::box_part;
use nurbix_brep::{
    boolean, extrude, fillet_edges, loft, revolve, tessellate_part, try_tessellate_face, Face,
    Frame, Loop2, Part, Profile, ProfileAxis, Seg2, TessParams, Xform,
};
use nurbix_mesh::csg::BoolOp;
use nurbix_mesh::tree::Tree;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

/// A plane at height `z` whose x axis is turned by `turn` about the upright.
fn level(x: f64, y: f64, z: f64, turn: f64) -> Frame {
    Frame::new(v(x, y, z), v(0.0, 0.0, 1.0), v(turn.cos(), turn.sin(), 0.0))
}

fn turned(points: &[[f64; 2]], axis: ProfileAxis) -> Part {
    let n = points.len();
    let line = |k: usize| Seg2::Line {
        a: points[k],
        b: points[(k + 1) % n],
    };
    let outline = Profile {
        outer: Loop2 {
            segs: (0..n).map(line).collect(),
        },
        holes: Vec::new(),
    };
    let front = Frame::new(Vec3::ZERO, v(0.0, -1.0, 0.0), v(1.0, 0.0, 0.0));
    revolve(&outline, &front, axis, std::f64::consts::TAU).expect("a turned hub")
}

/// Whether this share of a face's points at least lies on one of the part's own surfaces.
fn known(old: &Part, points: &[Vec3], r: f64, share: f64) -> bool {
    let near = |f: &Face, p: Vec3| {
        let (a, b) = f.surface.inverse(p, None);
        (f.surface.point(a, b) - p).length() < 1e-2 * r
    };
    let mut faces = old.faces.iter();
    faces.any(|f| {
        let on = points.iter().filter(|p| near(f, **p)).count();
        on as f64 >= share * points.len() as f64
    })
}

/// The edges between a face that is one of `under`'s and one that is not, all rounded with
/// radius `r`: as many faces more as edges, closed, no edge off its faces, and every ball of the
/// new faces just touching the solid as it was.
fn foot_is_rounded(name: &str, under: &Part, body: &Part, r: f64, edges: usize) {
    let fine = TessParams {
        deflection: 0.002 * r,
        max_angle: 0.05,
        refine: true,
    };
    let some = |f: &Face, n: usize| -> Vec<Vec3> {
        let mesh = try_tessellate_face(f, &fine).expect("a face's mesh");
        let step = 1 + mesh.vertices.len() / n;
        mesh.vertices.into_iter().step_by(step).collect()
    };
    let own: Vec<bool> = (body.faces.iter())
        .map(|f| known(under, &some(f, 40), r, 1.0))
        .collect();
    let all = body.edges();
    let picked: Vec<usize> = (0..all.len())
        .filter(|&k| {
            let uses = |f: &Face| {
                let mut on = f.loops.iter().flat_map(|l| &l.coedges);
                on.any(|c| Arc::ptr_eq(&c.edge, &all[k]))
            };
            let of: Vec<bool> = (body.faces.iter().zip(&own))
                .filter(|(f, _)| uses(f))
                .map(|(_, o)| *o)
                .collect();
            of.len() == 2 && of[0] != of[1]
        })
        .collect();
    assert_eq!(picked.len(), edges, "{name}: the foot's edges");
    let made = fillet_edges(body, &picked, r).unwrap_or_else(|e| panic!("{name}: {e:?}"));
    assert_eq!(
        made.faces.len(),
        body.faces.len() + edges,
        "{name}: a face for each edge"
    );
    let (mut mesh, report) = tessellate_part(&made, &fine);
    mesh.weld(1e-5);
    assert_eq!(report.failed_faces, 0, "{name}");
    assert!(mesh.is_watertight(), "{name}: open");
    for f in &made.faces {
        for c in f.loops.iter().flat_map(|l| &l.coedges) {
            let (a, b) = c.edge.range();
            for i in 0..=16 {
                let p = c.edge.curve.point(a + (b - a) * i as f64 / 16.0);
                let (s, t) = f.surface.inverse(p, None);
                let off = (f.surface.point(s, t) - p).length();
                assert!(off < 2e-4, "{name}: an edge {off:.1e} off its face");
            }
        }
    }
    let was = Tree::new(&tessellate_part(body, &fine).0);
    let mut rounds = 0;
    for f in &made.faces {
        let points = some(f, 200);
        // (a blade's face may go on a little past where its surface ended)
        if known(body, &points, r, 0.8) {
            continue;
        }
        rounds += 1;
        for p in points {
            let (s, t) = f.surface.inverse(p, None);
            let out = f.surface.normal(s, t) * if f.same_sense { r } else { -r };
            let gap = was.near(p + out, 0.0, f64::MAX)[0].0;
            assert!(
                (gap - r).abs() < 0.01 * r,
                "{name}: at {p:?} the ball is {gap} from the solid"
            );
        }
    }
    assert_eq!(rounds, edges, "{name}: rounds");
}

#[test]
fn the_foot_of_a_twisted_blade_is_rounded_all_round() {
    let plate = box_part(40.0, 34.0, 6.0).transformed(&Xform::translation(v(-20.0, -17.0, 0.0)));
    for (turn, grow, r) in [
        (0.2, 0.0, 1.0),
        (0.5, 2.0, 1.5),
        (-0.5, 0.0, 2.0),
        (0.0, -2.0, 1.0),
    ] {
        let (low, high) = (
            Profile::rectangle(14.0, 5.0),
            Profile::rectangle(14.0 + grow, 5.0 + grow),
        );
        let blade = loft(
            &low,
            &level(0.0, 0.0, 4.0, 0.0),
            &high,
            &level(0.0, 0.0, 20.0, turn),
        )
        .unwrap();
        let body = boolean(&plate, &blade, BoolOp::Union).unwrap();
        let name = format!("turned by {turn}, wider by {grow}");
        foot_is_rounded(&name, &plate, &body, r, 4);
    }
}

#[test]
fn the_foot_of_a_boss_on_a_drum_is_rounded_all_round() {
    let drum = turned(
        &[[-30.0, 0.0], [30.0, 0.0], [30.0, 8.0], [-30.0, 8.0]],
        ProfileAxis::X,
    );
    for (name, wide, turn, r) in [
        ("a key", 3.0, 0.0, 1.0),
        ("a wide round", 3.0, 0.0, 2.0),
        ("a thin key", 1.0, 0.0, 1.0),
        ("a twisted blade", 3.0, 0.3, 1.0),
    ] {
        let outline = Profile::rectangle(14.0, wide);
        let at = |z: f64, turn: f64| level(-7.0, -1.5, z, turn);
        let boss = match turn == 0.0 {
            true => extrude(&outline, &at(2.0, 0.0), 22.0).unwrap(),
            false => loft(&outline, &at(2.0, 0.0), &outline, &at(24.0, turn)).unwrap(),
        };
        let body = boolean(&drum, &boss, BoolOp::Union).unwrap();
        foot_is_rounded(name, &drum, &body, r, 4);
    }
}

#[test]
fn the_foot_of_a_boss_across_a_hubs_rim_is_rounded_all_round() {
    let hub = turned(
        &[[0.0, 0.0], [26.0, 0.0], [14.0, 9.0], [0.0, 9.0]],
        ProfileAxis::Y,
    );
    for turn in [0.0, 0.3] {
        let outline = Profile::rectangle(14.0, 3.0);
        let at = |z: f64, turn: f64| level(6.0, -4.3, z, turn);
        let boss = match turn == 0.0 {
            true => extrude(&outline, &at(2.0, 0.0), 22.0).unwrap(),
            false => loft(&outline, &at(2.0, 0.0), &outline, &at(24.0, turn)).unwrap(),
        };
        let body = boolean(&hub, &boss, BoolOp::Union).unwrap();
        foot_is_rounded(&format!("turned by {turn}"), &hub, &body, 1.0, 6);
    }
}
