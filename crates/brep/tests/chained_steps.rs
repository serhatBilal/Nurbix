//! One feature after another on the same solid: rounds that run on over earlier rounds, holes
//! through them, and what is left of it for the next step.

use nurbix_brep::primitives::{box_part, cylinder_part, cylinder_part_in, sphere_part};
use nurbix_brep::profile::{extrude_local, Loop2, Profile, Seg2};
use nurbix_brep::{
    boolean, continuity, fillet_chain, mass_props, round_hole, tangent_chain, tapered_extrude,
    tessellate_part, tessellate_part_healed, Curve, Frame, Part, Surface, TessParams, Xform,
};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, PI};
use std::sync::Arc;

/// The volume of a solid whose every edge is a curve (no row of points) walked once each way, by
/// two different faces, and whose mesh is closed.
fn volume(p: &Part) -> f64 {
    let mut uses: HashMap<_, Vec<(usize, bool)>> = HashMap::new();
    for (i, f) in p.faces.iter().enumerate() {
        for c in f.loops.iter().flat_map(|l| &l.coedges) {
            assert!(
                !matches!(c.edge.curve, Curve::Polyline(_)),
                "an edge of points"
            );
            let key = Arc::as_ptr(&c.edge);
            uses.entry(key).or_default().push((i, c.forward));
        }
    }
    for u in uses.values() {
        let whole = matches!(u[..], [(f, a), (g, b)] if a != b && f != g);
        assert!(whole, "an edge used {u:?}");
    }
    measured(p)
}

/// The volume of a solid whose mesh is closed.
fn measured(p: &Part) -> f64 {
    let params = TessParams::for_part(p);
    let (mut whole, report) = tessellate_part(p, &params);
    assert_eq!(report.failed_faces, 0);
    whole.weld(1e-5);
    assert!(whole.is_watertight());
    let fine = TessParams {
        deflection: 0.1 * params.deflection,
        max_angle: 0.1 * params.max_angle,
        ..params
    };
    let (mesh, tags, _) = tessellate_part_healed(p, &fine);
    mass_props(p, &mesh, &tags).volume
}

fn has_triangles(p: &Part) -> bool {
    (p.faces.iter()).any(|f| matches!(f.surface, Surface::Mesh(_)))
}

/// The edge nearest `p`.
fn edge_at(part: &Part, p: Vec3) -> usize {
    let far = |e: &Arc<nurbix_brep::Edge>| {
        let beside = |w: &[Vec3]| {
            let d = w[1] - w[0];
            let t = ((p - w[0]).dot(d) / d.dot(d)).clamp(0.0, 1.0);
            (w[0] + d * t - p).length()
        };
        let line = e.polyline(1e-3);
        line.windows(2).map(beside).fold(f64::MAX, f64::min)
    };
    let edges = part.edges();
    (0..edges.len())
        .min_by(|&a, &b| far(&edges[a]).total_cmp(&far(&edges[b])))
        .unwrap()
}

/// How many edges lie between faces that nearly touch along them and do not quite.
fn nearly_smooth(p: &Part) -> usize {
    let joins = continuity::joins(p, 5.0);
    let off = |j: &&(usize, continuity::Join)| j.1.report.angle_deg > 0.1;
    joins.iter().filter(off).count()
}

/// A hole that breaks through the wall of a post, over its rounded rim: the bore keeps no seam,
/// so its rim, which runs up the wall, over the round and across the top, goes in one piece.
#[test]
fn a_hole_over_a_rounded_rim_has_its_own_rim_rounded_all_along() {
    let post = cylinder_part(8.0, 16.0).transformed(&Xform::translation(Vec3::new(0.0, 0.0, -8.0)));
    let top = edge_at(&post, Vec3::new(8.0, 0.0, 8.0));
    let post = fillet_chain(&post, top, 0.326, false).unwrap();
    let axis = Vec3::new(-4.634, 6.3124, 0.0);
    let part = round_hole(&post, axis, Vec3::new(0.0, 0.0, 1.0), 1.476, None).unwrap();
    let whole = volume(&part);
    assert!(part.faces.iter().all(|f| f.loops.len() == 1));
    // up the wall
    let wall = edge_at(&part, Vec3::new(-5.2993, 5.9931, 0.0));
    let chain = tangent_chain(&part, wall);
    assert_eq!(chain.len(), 5, "{chain:?}");
    for (size, chamfer) in [(0.1, false), (0.2, true)] {
        let done = fillet_chain(&part, wall, size, chamfer).unwrap();
        let less = whole - volume(&done);
        // two edges up the wall and one across the top, at angles not far from square
        let one = size * size * if chamfer { 0.5 } else { 1.0 - PI / 4.0 };
        let about = one * (2.0 * 16.0 + 2.0);
        assert!((0.5..2.0).contains(&(less / about)), "{less} for {about}");
        assert!(chamfer || nearly_smooth(&done) == 0);
    }
}

/// The foot of a boss filled along two walls and the round corner between them: at its ends, on
/// slanting walls, the base goes on round the boss's corner and the fill ends in the walls' own
/// planes, taken on.
#[test]
fn a_fill_ends_on_the_planes_of_slanting_walls() {
    let corners = [
        [-4.0, 13.0],
        [0.0, 0.0],
        [8.0, 0.0],
        [10.0, 2.0],
        [10.0, 10.0],
    ];
    let line = |a: [f64; 2], b: [f64; 2]| Seg2::Line { a, b };
    for top in [[-4.0, 13.0], [-4.0, 8.0]] {
        let segs = vec![
            line(top, corners[1]),
            line(corners[1], corners[2]),
            Seg2::Arc {
                center: [8.0, 2.0],
                r: 2.0,
                a0: -FRAC_PI_2,
                a1: 0.0,
            },
            line(corners[3], corners[4]),
            line(corners[4], top),
        ];
        let outer = Loop2 { segs };
        let holes = vec![];
        let boss = extrude_local(&Profile { outer, holes }, 8.0).unwrap();
        let base = box_part(60.0, 60.0, 5.0)
            .transformed(&Xform::translation(Vec3::new(-30.0, -30.0, -5.0)));
        let part = boolean(&base, &boss, BoolOp::Union).unwrap();
        let foot = edge_at(&part, Vec3::new(4.0, 0.0, 0.0));
        assert_eq!(tangent_chain(&part, foot).len(), 3);
        let before = volume(&part);
        let r = 1.0;
        let done = fillet_chain(&part, foot, r, false).unwrap();
        // the section and how far its middle stands off the wall; the slanting walls' planes
        // cut the fill there a little short of its walls' ends, or past them
        let section = r * r * (1.0 - PI / 4.0);
        let off = r * (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI);
        let slant = |along: f64, across: f64| off * along / across;
        let long = 8.0 + slant(-4.0, top[1]) + 8.0 + slant(10.0 - top[1], 14.0);
        let more = section * (long + (2.0 + off) * FRAC_PI_2);
        let got = volume(&done) - before;
        assert!((got - more).abs() < 2e-5, "{got} for {more}");
        assert_eq!(done.faces.len(), part.faces.len() + 3);
    }
}

/// A block drawn up twisting and tapering, one of its bottom edges rounded: the next round runs
/// along the bottom, over that round and up the side, its balls reaching out past the ends of
/// the free-form faces.
#[test]
fn a_twisted_blocks_edges_rounded_over_an_earlier_round() {
    let base = Profile::rectangle(8.0, 6.0);
    let block = tapered_extrude(&base, &Frame::world(), 10.0, 0.6, 0.7).unwrap();
    let corner = |p: Vec3| {
        let all = block.edges();
        let ends = all.iter().flat_map(|e| [e.start, e.end]);
        ends.min_by(|a, b| (*a - p).length().total_cmp(&(*b - p).length()))
            .unwrap()
    };
    // the bottom's corners, and one bottom edge rounded
    let low = [(0.0, 0.0), (0.0, 6.0), (8.0, 6.0)].map(|(x, y)| corner(Vec3::new(x, y, 0.0)));
    let side = (low[0] + low[1]) * 0.5;
    let once = fillet_chain(&block, edge_at(&block, side), 0.313, false).unwrap();
    let whole = volume(&once);
    let along = edge_at(&once, (low[1] + low[2]) * 0.5);
    let chain = tangent_chain(&once, along);
    assert_eq!(chain.len(), 3, "{chain:?}");
    for (size, chamfer) in [(0.05, false), (0.18, false), (0.15, true)] {
        let done = fillet_chain(&once, along, size, chamfer).unwrap();
        let less = whole - volume(&done);
        let one = size * size * if chamfer { 0.5 } else { 1.0 - PI / 4.0 };
        let about = one * 18.7;
        assert!((0.6..1.7).contains(&(less / about)), "{less} for {about}");
        assert_eq!(done.faces.len(), once.faces.len() + 3);
        assert!(chamfer || nearly_smooth(&done) == 0);
    }
}

/// The rim of a bore drilled aslant, an ellipse whose angle changes all the way round: rounded
/// and bevelled with true curves, small and nearly half as large as the bore.
#[test]
fn the_rim_of_a_slanting_bore_is_rounded_exactly() {
    let block = box_part(20.0, 20.0, 12.0);
    let (lean, bore) = (30f64.to_radians(), 2.0);
    let axis = Vec3::new(lean.sin(), 0.0, lean.cos());
    let mid = Vec3::new(10.0, 10.0, 12.0);
    let drill = cylinder_part(bore, 60.0)
        .transformed(&Xform::translation(Vec3::new(0.0, 0.0, -30.0)))
        .transformed(&Xform::rotation_about(Vec3::new(0.0, 1.0, 0.0), lean))
        .transformed(&Xform::translation(mid));
    let part = boolean(&block, &drill, BoolOp::Subtract).unwrap();
    let whole = volume(&part);
    let rim = edge_at(&part, mid + Vec3::new(bore / lean.cos(), 0.0, 0.0));
    // the area taken off across the rim, added up along it (the outward normals `turn` apart)
    let along = |across: &dyn Fn(f64) -> f64| -> f64 {
        let n = 2000;
        let at = |i: usize| {
            let a = 2.0 * PI * i as f64 / n as f64;
            Vec3::new(bore / lean.cos() * a.cos(), bore * a.sin(), 0.0)
        };
        let step = |i: usize| {
            let p = (at(i) + at(i + 1)) * 0.5;
            let wall = axis * p.dot(axis) - p;
            let turn = (wall.z / wall.length()).acos();
            across(turn) * (at(i + 1) - at(i)).length()
        };
        (0..n).map(step).sum()
    };
    for (size, chamfer) in [(0.05, false), (0.05, true), (0.9, false), (0.6, true)] {
        let done = fillet_chain(&part, rim, size, chamfer).unwrap();
        let less = whole - volume(&done);
        let about = match chamfer {
            true => along(&|turn| 0.5 * turn.sin()),
            false => along(&|turn| (0.5 * turn).tan() - 0.5 * turn),
        } * size
            * size;
        // (more is taken than along a straight edge: the rim lies on the inside of the bend)
        let most = 1.0 + size;
        assert!(
            (0.99..most).contains(&(less / about)),
            "{size} {chamfer}: {less} for {about}"
        );
        assert!(chamfer || nearly_smooth(&done) == 0);
    }
}

/// Two bores of nearly one size crossing a little off each other: what is left of the wall of
/// the first at the crossing is a neck too narrow for a corner of either of its ends.
#[test]
fn bores_of_nearly_one_size_cross() {
    let (a, b) = (5.0f64, 5.05f64);
    for off in [0.051, 0.0525, 0.06, 0.1] {
        let block = box_part(40.0, 40.0, 40.0);
        let mid = Vec3::new(20.0, 20.0, 20.0);
        let first = round_hole(&block, mid, Vec3::new(1.0, 0.0, 0.0), 2.0 * a, None).unwrap();
        let at = mid + Vec3::new(0.0, 0.0, off);
        let both = round_hole(&first, at, Vec3::new(0.0, 1.0, 0.0), 2.0 * b, None).unwrap();
        assert!(!has_triangles(&both), "{off}: left as triangles");
        // what the two have in common: at each height a rectangle
        let n = 200_000;
        let common: f64 = (0..n)
            .map(|k| {
                let z = a * (2.0 * (k as f64 + 0.5) / n as f64 - 1.0);
                let wide = |r: f64, z: f64| 2.0 * (r * r - z * z).max(0.0).sqrt();
                wide(a, z) * wide(b, z - off) * 2.0 * a / n as f64
            })
            .sum();
        let want = 64_000.0 - 40.0 * std::f64::consts::PI * (a * a + b * b) + common;
        let got = measured(&both);
        assert!((got - want).abs() < 1e-5 * want, "{off}: {got}, not {want}");
    }
}

/// A ball with three flats that nearly touch each other, one a little up and one a little down:
/// their rims leave no way from pole to pole between them.
#[test]
fn a_ball_with_three_flats_keeps_its_face() {
    let r = 5.0;
    let wide = 58.5f64.to_radians();
    let mut part = sphere_part(r);
    for (turn, up) in [(0.0f64, 15.0f64), (120.0, -15.0), (240.0, 0.0)] {
        let (turn, up) = (turn.to_radians(), up.to_radians());
        let dir = Vec3::new(up.cos() * turn.cos(), up.cos() * turn.sin(), up.sin());
        let frame = Frame::new(dir * (r * wide.cos()), dir, Vec3::new(0.0, 0.0, 1.0));
        let tool = cylinder_part_in(frame, 2.0 * r, 2.0 * r);
        part = boolean(&part, &tool, BoolOp::Subtract).unwrap();
        assert!(!has_triangles(&part), "left as triangles");
    }
    let high = r * (1.0 - wide.cos());
    let cap = PI * high * high * (3.0 * r - high) / 3.0;
    let want = 4.0 / 3.0 * PI * r * r * r - 3.0 * cap;
    let got = measured(&part);
    assert!((got - want).abs() < 1e-5 * want, "{got}, not {want}");
}
