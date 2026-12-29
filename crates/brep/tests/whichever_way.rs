//! Rounds and bevels of typical parts that must come out alike however the part is given: with a
//! flat side in the pieces a boolean leaves or in one, square to the axes or turned at a slant.
//! And what they must come out as, where that is known.

use nurbix_brep::primitives::{box_part, cylinder_part};
use nurbix_brep::profile::{Loop2, Seg2};
use nurbix_brep::{
    boolean, chamfer_edges, extrude, fillet_edges, revolve, tessellate_part, unify, Curve, Edge,
    FilletError, Frame, Part, Profile, ProfileAxis, TessParams, Xform,
};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::f64::consts::PI;
use std::sync::Arc;

/// What a round of radius 1 takes along a square edge of length 1.
const K: f64 = 1.0 - PI / 4.0;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn block(at: [f64; 3], size: [f64; 3]) -> Part {
    let [w, d, h] = size;
    box_part(w, d, h).transformed(&Xform::translation(v(at[0], at[1], at[2])))
}

fn rod(at: [f64; 3], radius: f64, height: f64) -> Part {
    cylinder_part(radius, height).transformed(&Xform::translation(v(at[0], at[1], at[2])))
}

fn with(a: Part, b: &Part) -> Part {
    boolean(&a, b, BoolOp::Union).unwrap()
}

fn without(a: Part, b: &Part) -> Part {
    boolean(&a, b, BoolOp::Subtract).unwrap()
}

fn outline(points: &[[f64; 2]]) -> Profile {
    let next = |i: usize| points[(i + 1) % points.len()];
    let segs = (0..points.len()).map(|i| Seg2::Line {
        a: points[i],
        b: next(i),
    });
    Profile {
        outer: Loop2 {
            segs: segs.collect(),
        },
        holes: vec![],
    }
}

/// The outline `points` (x and z) as deep as `depth` from `y` on.
fn standing(points: &[[f64; 2]], y: f64, depth: f64) -> Part {
    let at = Frame::new(v(0.0, y, 0.0), v(0.0, -1.0, 0.0), v(1.0, 0.0, 0.0));
    extrude(&outline(points), &at, -depth).unwrap()
}

fn stepped_block() -> Part {
    let two = with(
        block([0.0; 3], [40.0, 30.0, 10.0]),
        &block([0.0, 0.0, 10.0], [26.0, 30.0, 8.0]),
    );
    with(two, &block([0.0, 0.0, 18.0], [14.0, 16.0, 8.0]))
}

/// A bracket with a thin gusset in its corner.
fn bracket() -> Part {
    let ell = [
        [0.0, 0.0],
        [40.0, 0.0],
        [40.0, 6.0],
        [6.0, 6.0],
        [6.0, 30.0],
        [0.0, 30.0],
    ];
    let gusset = standing(&[[6.0, 6.0], [24.0, 6.0], [6.0, 24.0]], 13.0, 4.0);
    with(standing(&ell, 0.0, 30.0), &gusset)
}

/// Half a ring of 15 to 25 and 8 high.
fn half_ring() -> Part {
    let section = outline(&[[15.0, 0.0], [25.0, 0.0], [25.0, 8.0], [15.0, 8.0]]);
    let at = Frame::new(Vec3::ZERO, v(0.0, -1.0, 0.0), v(1.0, 0.0, 0.0));
    revolve(&section, &at, ProfileAxis::Y, PI).unwrap()
}

/// Two eyes and a bar between them.
fn link() -> Part {
    let eyes = with(rod([0.0; 3], 10.0, 10.0), &rod([40.0, 0.0, 0.0], 7.0, 10.0));
    let whole = with(eyes, &block([0.0, -4.0, 2.0], [40.0, 8.0, 6.0]));
    let one = without(whole, &rod([0.0; 3], 5.0, 10.0));
    without(one, &rod([40.0, 0.0, 0.0], 3.5, 10.0))
}

fn dovetail() -> Part {
    let section = [
        [0.0, 0.0],
        [40.0, 0.0],
        [40.0, 10.0],
        [28.0, 10.0],
        [32.0, 18.0],
        [8.0, 18.0],
        [12.0, 10.0],
        [0.0, 10.0],
    ];
    standing(&section, 0.0, 30.0)
}

fn shaft_with_a_flat() -> Part {
    let flat = block([-12.0, 7.0, 25.0], [24.0, 6.0, 16.0]);
    without(cylinder_part(10.0, 40.0), &flat)
}

/// Two bosses of unlike height with an arm between them that narrows from the one to the other,
/// and a bore in the greater.
fn lever() -> Part {
    let bosses = with(cylinder_part(10.0, 16.0), &rod([45.0, 0.0, 0.0], 6.0, 8.0));
    let arm = outline(&[[0.0, -8.0], [45.0, -5.0], [45.0, 5.0], [0.0, 8.0]]);
    let arm = extrude(&arm, &Frame::world(), 6.0).unwrap();
    without(with(bosses, &arm), &cylinder_part(5.0, 16.0))
}

/// The edge through `at`, which is nearer its middle than any other's.
fn edge(part: &Part, at: Vec3) -> usize {
    let off = |i: &usize| {
        let e = &part.edges()[*i];
        let (a, b) = e.range();
        (e.curve.point(0.5 * (a + b)) - at).length()
    };
    let found = (0..part.edges().len()).min_by(|a, b| off(a).total_cmp(&off(b)));
    let found = found.unwrap();
    assert!(off(&found) < 1e-6, "no edge's middle at {at:?}");
    found
}

fn volume(part: &Part) -> f64 {
    let of = |deflection: f64| {
        let fine = TessParams {
            deflection,
            max_angle: 8.0 * deflection.sqrt(),
            refine: true,
        };
        let (mut mesh, report) = tessellate_part(part, &fine);
        assert_eq!(report.failed_faces, 0);
        mesh.weld(1e-6);
        assert!(mesh.is_watertight(), "closed solid");
        mesh.signed_volume()
    };
    let (rough, fine) = (of(4e-4), of(1e-4));
    fine + (fine - rough) / 3.0
}

/// How far the faces' own edges lie beside them, at the most.
fn loose(part: &Part) -> f64 {
    let mut off: f64 = 0.0;
    for f in &part.faces {
        for c in f.loops.iter().flat_map(|l| &l.coedges) {
            let (a, b) = c.edge.range();
            for k in 0..=16 {
                let p = c.edge.curve.point(a + (b - a) * k as f64 / 16.0);
                let (s, t) = f.surface.inverse(p, None);
                off = off.max((f.surface.point(s, t) - p).length());
            }
        }
    }
    off
}

/// What rounding (or bevelling) the edges with their middles at `at` adds to the part's volume:
/// the same for the part as it is, with its split sides made one, and turned at a slant.
fn added(part: &Part, at: &[[f64; 3]], size: f64, bevel: bool) -> Result<f64, FilletError> {
    let slant = Xform::rotation_about(v(0.36, 0.48, 0.8), 0.7)
        .then(&Xform::translation(v(13.0, -7.0, 5.0)));
    let given = [
        (part.clone(), Xform::IDENTITY),
        (unify(part), Xform::IDENTITY),
        (part.transformed(&slant), slant),
    ];
    let mut each = given.iter().map(|(p, x)| {
        let place = |q: &[f64; 3]| edge(p, x.point(v(q[0], q[1], q[2])));
        let picked: Vec<usize> = at.iter().map(place).collect();
        let made = match bevel {
            true => chamfer_edges(p, &picked, size),
            false => fillet_edges(p, &picked, size),
        }?;
        assert!(loose(&made) < 1e-3 * size, "{at:?}: {}", loose(&made));
        Ok(volume(&made) - volume(p))
    });
    let first = each.next().unwrap();
    for other in each {
        match (&first, &other) {
            (Ok(a), Ok(b)) => {
                let near = 2e-3 * (size * size).max(a.abs());
                assert!((a - b).abs() < near, "{at:?}: {a} and {b}");
            }
            (Err(_), Err(_)) => {}
            _ => panic!("{at:?}: {first:?} and {other:?}"),
        }
    }
    first
}

fn near(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() < tol, "{a} and not {b}");
}

/// The front of the block is in three pieces, one over the other: an edge along the top of one
/// ends where the next goes on in the same plane, and its bevel ends there too.
#[test]
fn an_edge_ends_where_its_flat_side_goes_on_in_another_piece() {
    let part = stepped_block();
    assert!(unify(&part).faces.len() < part.faces.len());
    // (the middle of the edge, how long it is)
    let edges = [
        ([20.0, 0.0, 18.0], 12.0),
        ([0.0, 23.0, 18.0], 14.0),
        ([26.0, 30.0, 14.0], 8.0),
        ([14.0, 0.0, 22.0], 8.0),
        ([0.0, 16.0, 22.0], 8.0),
    ];
    for (at, long) in edges {
        for size in [0.5, 1.0, 2.0] {
            let taken = |k: f64| -k * size * size * long;
            near(added(&part, &[at], size, true).unwrap(), taken(0.5), 1e-4);
            near(added(&part, &[at], size, false).unwrap(), taken(K), 1e-2);
        }
    }
    // the foot of the upper step with the step's own corner
    for at in [[14.0, 8.0, 18.0], [7.0, 16.0, 18.0]] {
        let corner = if at[0] > 10.0 {
            [14.0, 0.0, 22.0]
        } else {
            [0.0, 16.0, 22.0]
        };
        added(&part, &[at, corner], 1.0, true).unwrap();
        added(&part, &[at, corner], 1.0, false).unwrap();
    }
}

/// A round along an arc and one along the straight edge that stands on its end, the third edge
/// of the corner left sharp: they meet in the line their tubes cross in.
#[test]
fn a_round_along_an_arc_meets_one_along_a_straight_edge() {
    let part = half_ring();
    let top = [0.0, 25.0, 8.0];
    let foot = [0.0, 25.0, 0.0];
    let ends = [[-25.0, 0.0, 4.0], [25.0, 0.0, 4.0]];
    for (size, taken) in [(0.5, -4.6289), (1.0, -18.452)] {
        for rim in [top, foot] {
            for end in ends {
                let one = added(&part, &[rim, end], size, false).unwrap();
                near(one, taken, 2e-3 * taken.abs());
            }
        }
        // (the inner wall's too)
        for rim in [[0.0, 15.0, 8.0], [0.0, 15.0, 0.0]] {
            added(&part, &[rim, [-15.0, 0.0, 4.0]], size, false).unwrap();
        }
    }
    // the borders lie on their faces as closely as anywhere
    let picked = [
        edge(&part, v(0.0, 25.0, 8.0)),
        edge(&part, v(25.0, 0.0, 4.0)),
    ];
    let made = fillet_edges(&part, &picked, 0.5).unwrap();
    assert_eq!(made.faces.len(), part.faces.len() + 2);
    assert!(loose(&made) < 1e-5, "{}", loose(&made));
}

/// A round that fills in and one that takes off, at one corner: what the one has filled in does
/// not hang over what the other takes, nor is it cut open there.
#[test]
fn no_fill_hangs_over_a_cut() {
    let part = dovetail();
    // the foot of the slanting wall, and the front edges of the floor beside it and of the wall
    let foot = [28.0, 15.0, 10.0];
    for size in [0.5, 1.0] {
        for front in [[34.0, 0.0, 10.0], [34.0, 30.0, 10.0], [30.0, 0.0, 14.0]] {
            added(&part, &[foot, front], size, false).unwrap();
        }
    }
    // a ledge that runs out to nothing at both ends, narrower there than the rounds of its rim
    // and of its foot: refused, whichever way the part lies
    let shaft = shaft_with_a_flat();
    for size in [0.5, 1.0] {
        let both = [[0.0, 10.0, 25.0], [0.0, 7.0, 25.0]];
        assert!(added(&shaft, &both, size, false).is_err());
    }
}

/// The upright foot of a bar beside a round eye and its top's: the one runs on up along the
/// other's own round.
#[test]
fn a_foot_runs_on_along_another_one() {
    let part = link();
    let x = 84f64.sqrt();
    for size in [0.5, 1.0] {
        let two = added(&part, &[[x, -4.0, 5.0], [10.0, 0.0, 8.0]], size, false);
        let other = added(&part, &[[x, 4.0, 5.0], [10.0, 0.0, 2.0]], size, false);
        near(two.unwrap(), other.unwrap(), 1e-2 * size * size);
    }
    // a hollow one with the edge that runs along the bar's top: the foot goes on down over that
    // round and ends back along the third edge of the corner, whichever way the part lies
    let along = 0.5 * (x + 40.0 - 33f64.sqrt());
    for side in [-4.0, 4.0] {
        let two = added(&part, &[[10.0, 0.0, 8.0], [along, side, 8.0]], 1.0, false);
        near(two.unwrap(), -3.528, 5e-3);
    }
}

/// The foot of a hole's wall and the rim of a deeper hole in its floor, which cuts that foot: the
/// foot runs on over the rim's round, and nothing is left open between the two.
#[test]
fn a_foot_runs_on_over_the_rim_that_cuts_it() {
    let block = block([-16.0, -28.0, 0.0], [32.0, 57.0, 29.0]);
    let wide = without(block, &rod([-1.5, -3.5, 14.0], 6.0, 20.0));
    let part = without(wide, &rod([-4.0, 3.0, 8.0], 3.0, 30.0));
    // (an arc about `c` in the wide hole's floor whose middle lies as `fits` tells)
    let all = part.edges();
    let arc = |c: [f64; 2], r: f64, fits: &dyn Fn(Vec3) -> bool| {
        let mut middles = all.iter().map(|e| {
            let (a, b) = e.range();
            e.curve.point(0.5 * (a + b))
        });
        let on = |p: &Vec3| {
            let off = (p.x - c[0]).hypot(p.y - c[1]) - r;
            (p.z - 14.0).abs() < 1e-6 && off.abs() < 1e-6 && fits(*p)
        };
        let p = middles.find(on).expect("an arc there");
        [p.x, p.y, p.z]
    };
    let foot = arc([-1.5, -3.5], 6.0, &|p| p.y < -3.6 || p.x > 0.0);
    let rim = arc([-4.0, 3.0], 3.0, &|p| p.y < 3.0);
    for size in [0.3, 0.5] {
        let by = added(&part, &[foot, rim], size, false).unwrap();
        assert!(by > 0.0, "{by}");
    }
}

/// The foot of a bar where it runs into round eyes, up one side, over its top and down the other
/// (or all round it): the round over the top goes first, and those at the sides end on it.
#[test]
fn the_foot_of_a_bar_on_a_round_eye_is_rounded_over_its_corners() {
    // a lever: its arm grows narrower from the one eye to the other
    let sides = [[0.0, -8.0], [45.0, -5.0], [45.0, 5.0], [0.0, 8.0]];
    let up = Frame::new(Vec3::ZERO, v(0.0, 0.0, 1.0), v(1.0, 0.0, 0.0));
    let arm = extrude(&outline(&sides), &up, 6.0).unwrap();
    let eyes = with(rod([0.0; 3], 10.0, 16.0), &rod([45.0, 0.0, 0.0], 6.0, 8.0));
    let lever = without(with(eyes, &arm), &rod([0.0; 3], 5.0, 16.0));
    // (the upright edges at the eyes, and the arcs between them, not the whole circles)
    let foot = |part: &Part, low: f64| -> Vec<usize> {
        let all = part.edges();
        let on = |e: &Edge| {
            let (a, b) = e.range();
            let d = e.end - e.start;
            let upright = d.x.hypot(d.y) < 1e-9;
            let arc = matches!(e.curve, Curve::Circle { .. });
            let above = e.curve.point(0.5 * (a + b)).z > low;
            d.length() > 1e-9 && above && (upright || arc)
        };
        (0..all.len()).filter(|&i| on(&all[i])).collect()
    };
    for (part, low, count) in [(&lever, 0.5, 6), (&link(), 1.0, 8)] {
        let foot = foot(part, low);
        assert_eq!(foot.len(), count);
        for size in [0.5, 1.0] {
            for bevel in [false, true] {
                let made = match bevel {
                    true => chamfer_edges(part, &foot, size),
                    false => fillet_edges(part, &foot, size),
                };
                let made = made.unwrap_or_else(|e| panic!("{size} {bevel}: {e:?}"));
                assert_eq!(made.faces.len(), part.faces.len() + count);
                assert!(loose(&made) < 1e-4, "{}", loose(&made));
                assert!(volume(&made) > volume(part));
            }
        }
    }
}

/// Every edge of a block with two steps bevelled, the seams the union has left on its sides picked
/// with them: the upright edge of the upper step first, then the feet that run round it, then the
/// rims, which run round the ends of those.
#[test]
fn every_edge_of_a_block_with_steps_is_bevelled() {
    let part = stepped_block();
    let all: Vec<usize> = (0..part.edges().len()).collect();
    let made = |size: f64| {
        let made = chamfer_edges(&part, &all, size).unwrap();
        assert!(loose(&made) < 1e-9);
        volume(&made) - volume(&part)
    };
    for size in [0.5f64, 1.0, 2.0] {
        // (444 of edges that stand out, 60 of hollow ones, and what their corners take less)
        let taken = -0.5 * (444.0 - 60.0) * size.powi(2) + 9.800252 * size.powi(3);
        near(made(size), taken, 1e-4 * size * size);
    }
}

/// Every edge of a bracket with a gusset: the hollow ones go round into each other, and the
/// outer ones round their ends. Nothing stands out in the bracket's inner corners.
#[test]
fn every_edge_of_a_bracket_is_rounded() {
    let part = unify(&bracket());
    let all: Vec<usize> = (0..part.edges().len()).collect();
    for size in [0.5, 1.0, 2.0] {
        let made = fillet_edges(&part, &all, size).unwrap();
        assert!(loose(&made) < 1e-3 * size);
        // (what the edges take goes with the square of the size, what their corners do with its
        // third power)
        let taken = -82.0015 * size.powi(2) + 2.2280 * size.powi(3);
        near(volume(&made) - volume(&part), taken, 1e-3 * size * size);
        // (the inner corners' ends: a ball that rolls along them leaves nothing there)
        for y in [0.0, 30.0] {
            let corner = v(6.0, y, 6.0);
            let far = |f: &nurbix_brep::Face| {
                let at = f.loops.iter().flat_map(|l| &l.coedges);
                at.map(|c| (c.edge.start - corner).length())
                    .fold(f64::MAX, f64::min)
            };
            let nearest = made.faces.iter().map(far).fold(f64::MAX, f64::min);
            assert!(nearest > 0.9 * size, "{nearest}");
        }
    }
}

/// The edge of `part` that runs between two places.
fn between(part: &Part, a: [f64; 3], b: [f64; 3]) -> usize {
    let near = |p: Vec3, q: [f64; 3]| (p - v(q[0], q[1], q[2])).length() < 1e-3;
    let all = part.edges();
    let mut at = all
        .iter()
        .enumerate()
        .filter(|(_, e)| near(e.start, a) && near(e.end, b) || near(e.start, b) && near(e.end, a));
    at.next().unwrap().0
}

/// A hollow upright edge and one of the two rims at its foot: what fills the first in has the rim
/// run on round it, and the rim's round ends there in a flat cap, one more face. No side of a
/// cutter is left on the skin, and no edge is parted where a cutter had a corner.
#[test]
fn a_rim_beside_a_filled_corner_ends_in_one_flat_cap() {
    let fork = without(
        block([0.0; 3], [40.0, 24.0, 20.0]),
        &block([15.0, 7.0, -1.0], [30.0, 10.0, 22.0]),
    );
    let foot = [15.0, 7.0, 0.0];
    let hollow = between(&fork, foot, [15.0, 7.0, 20.0]);
    let short = between(&fork, foot, [15.0, 17.0, 0.0]);
    let long = between(&fork, foot, [40.0, 7.0, 0.0]);
    for rim in [short, long] {
        for size in [0.5, 1.0, 2.0] {
            let made = fillet_edges(&fork, &[hollow, rim], size).unwrap();
            assert_eq!(made.faces.len(), fork.faces.len() + 3, "{size}");
            assert!(loose(&made) < 1e-4);
            let length = if rim == short { 10.0 } else { 25.0 };
            // (the rim's round stops where the filling begins)
            let k = K * size * size;
            let taken = k * (20.0 - (length - size));
            let off = volume(&made) - volume(&fork) - taken;
            assert!(off.abs() < 0.02 * size.powi(3), "{size}: {off}");
        }
    }
}

/// A round along an edge that ends at a slope leaning back over it goes on under the slope as far
/// as that one's plane, in one step with the two others at its other end as alone.
#[test]
fn a_round_that_ends_under_a_slope_reaches_it() {
    let tail = [
        [0.0, 0.0],
        [40.0, 0.0],
        [40.0, 10.0],
        [28.0, 10.0],
        [32.0, 18.0],
        [8.0, 18.0],
        [12.0, 10.0],
        [0.0, 10.0],
    ];
    let part = standing(&tail, 0.0, 30.0);
    let corner = [40.0, 30.0, 10.0];
    let three = [[40.0, 30.0, 0.0], [40.0, 0.0, 10.0], [28.0, 30.0, 10.0]];
    let picks = three.map(|to| between(&part, corner, to));
    let made = fillet_edges(&part, &picks, 1.0).unwrap();
    // (three rounds and the ball between them)
    assert_eq!(made.faces.len(), part.faces.len() + 4);
    let short = |e: &Arc<Edge>| (e.end - e.start).length() < 0.5;
    assert!(!made.edges().iter().any(short));
}

/// A tab whose round end bulges a little past its flat sides: the edge between the two is hollow,
/// by a few degrees. A small bevel fills it in; a wide one, whose line between the two faces runs
/// inside the solid, is refused, and cuts nothing off.
#[test]
fn a_bevel_that_would_turn_over_is_refused() {
    let (r, over) = (1.41f64, 4.7f64.to_radians());
    let high = 2.0 * r * over.cos();
    let line = |a: [f64; 2], b: [f64; 2]| Seg2::Line { a, b };
    let end = Seg2::Arc {
        center: [-r * over.sin(), 0.5 * high],
        r,
        a0: 0.5 * PI - over,
        a1: 1.5 * PI + over,
    };
    let segs = vec![
        line([0.0, 0.0], [15.0, 0.0]),
        line([15.0, 0.0], [15.0, high]),
        line([15.0, high], [0.0, high]),
        end,
    ];
    let outline = Profile {
        outer: Loop2 { segs },
        holes: vec![],
    };
    let flat = Frame::new(v(0.0, 0.0, 0.0), v(0.0, 0.0, 1.0), v(1.0, 0.0, 0.0));
    let tab = extrude(&outline, &flat, 1.3).unwrap();
    let edge = between(&tab, [0.0; 3], [0.0, 0.0, 1.3]);
    for size in [0.1, 0.5, 1.0] {
        let why = chamfer_edges(&tab, &[edge], size);
        assert!(why.is_err(), "{size}");
    }
    let made = chamfer_edges(&tab, &[edge], 0.05).unwrap();
    assert_eq!(made.faces.len(), tab.faces.len() + 1);
    let more = volume(&made) - volume(&tab);
    assert!(more > 1e-5 && more < 2e-4, "{more}");
}

/// A hole whose rim's round just reaches past the foot of a boss close by, by less than a mesh
/// shows: refused, or cut off by the boss, but never a solid whose borders cross.
#[test]
fn a_round_that_grazes_a_boss_is_no_open_solid() {
    let plate = block([0.0; 3], [40.0, 40.0, 10.0]);
    let part = without(
        with(plate, &rod([20.0, 12.0, 10.0], 4.0, 5.0)),
        &rod([20.0, 20.0, -1.0], 3.0, 12.0),
    );
    // (a wall of just one between the two)
    let rim = |e: &Arc<Edge>| match &e.curve {
        Curve::Circle { frame, radius } => {
            (frame.o - v(20.0, 20.0, 10.0)).length() < 1e-6 && *radius < 3.5
        }
        _ => false,
    };
    let rim = part.edges().iter().position(rim).unwrap();
    let whole = |p: &Part| {
        let mut fine = TessParams::for_part(p);
        fine.deflection = 1e-3;
        let (mut mesh, told) = tessellate_part(p, &fine);
        mesh.weld(1e-6);
        told.failed_faces == 0 && mesh.is_watertight()
    };
    for bevel in [false, true] {
        let make = |size: f64| match bevel {
            true => chamfer_edges(&part, &[rim], size),
            false => fillet_edges(&part, &[rim], size),
        };
        assert!(whole(&make(0.99).unwrap()), "{bevel}");
        for size in [1.0005, 1.001, 1.002, 1.004, 1.01] {
            assert!(make(size).as_ref().map_or(true, whole), "{bevel} {size}");
        }
    }
}

#[test]
fn every_edge_of_a_shaft_with_a_flat_is_bevelled() {
    // (the step the flat ends in is hollow at its foot: what fills it lifts the corners at its
    // ends off the flat, and they are no corners left sharp for that)
    let part = shaft_with_a_flat();
    let slant = Xform::rotation_about(v(0.36, 0.48, 0.8), 0.7);
    let every: Vec<usize> = (0..part.edges().len()).collect();
    for size in [0.3, 1.0] {
        let made = chamfer_edges(&part, &every, size).unwrap();
        assert_eq!(made.faces.len(), 12, "size {size}");
        assert!(loose(&made) < 1e-5, "size {size}");
        let turned = chamfer_edges(&part.transformed(&slant), &every, size).unwrap();
        near(volume(&turned), volume(&made), 1e-3);
        // the rim at the foot, all round: the cone it takes
        let foot: Vec<usize> = (every.iter().copied())
            .filter(|&i| part.edges()[i].start.z < 1e-9)
            .collect();
        let others: Vec<usize> = every
            .iter()
            .copied()
            .filter(|i| !foot.contains(i))
            .collect();
        let without_it = chamfer_edges(&part, &others, size).unwrap();
        let cone = PI * size * size * (10.0 - size / 3.0);
        near(volume(&without_it) - volume(&made), cone, 1e-3);
    }
}

#[test]
fn a_bevelled_outline_goes_on_over_what_fills_its_hollow_corners() {
    let part = lever();
    let every: Vec<usize> = (0..part.edges().len()).collect();
    let size = 0.5;
    let made = chamfer_edges(&part, &every, size).unwrap();
    assert_eq!(made.faces.len(), 29);
    // nowhere does the foot reach the walls it had (by the size, but in the hollow corners, where
    // what fills them stands a little before them)
    let old = part.edges();
    let foot: Vec<_> = (old.iter())
        .filter(|e| e.start.z.abs() < 1e-9 && e.end.z.abs() < 1e-9)
        .collect();
    let beside = |q: Vec3| {
        let near = foot.iter().map(|e| {
            let (a, b) = e.range();
            let t = e.curve.inverse(q).clamp(a.min(b), a.max(b));
            (e.curve.point(t) - q).length()
        });
        near.fold(f64::MAX, f64::min)
    };
    for e in made.edges() {
        let (a, b) = e.range();
        for k in 0..=8 {
            let q = e.curve.point(a + (b - a) * k as f64 / 8.0);
            assert!(q.z > 1e-6 || beside(q) > 0.6 * size, "{q:?}");
        }
    }
    // the same from the other side
    let over = Xform::rotation_about(v(1.0, 0.0, 0.0), PI);
    let turned = chamfer_edges(&part.transformed(&over), &every, size).unwrap();
    near(volume(&turned), volume(&made), 1e-3);
}

#[test]
fn a_bevelled_shaft_has_a_closed_mesh_however_fine() {
    // (a border runs a hair past a corner of the round side and comes back there: at some
    // finenesses inside and outside changed places along it)
    let part = shaft_with_a_flat();
    let s = 51.0f64.sqrt();
    let picked = [
        between(&part, [10.0, 0.0, 40.0], [s, 7.0, 40.0]),
        between(&part, [-s, 7.0, 40.0], [s, 7.0, 40.0]),
        edge(&part, v(0.0, 10.0, 25.0)),
        edge(&part, v(s, 7.0, 32.5)),
    ];
    let made = chamfer_edges(&part, &picked, 0.5).unwrap();
    let as_shown = TessParams::for_part(&made);
    let by = |k: f64| TessParams {
        deflection: k * as_shown.deflection,
        ..as_shown
    };
    let finest = TessParams {
        deflection: 1e-3,
        max_angle: 0.05,
        refine: true,
    };
    for fine in [
        by(1.0),
        by(0.1),
        by(0.03),
        by(0.015),
        by(0.012),
        by(0.01),
        finest,
    ] {
        let (mut mesh, report) = tessellate_part(&made, &fine);
        assert_eq!(report.failed_faces, 0);
        mesh.weld(1e-5);
        assert!(mesh.is_watertight(), "deflection {}", fine.deflection);
    }
}
