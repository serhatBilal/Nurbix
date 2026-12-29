//! Rounds and bevels that leave nothing of a face between them: the top of a wall whose two rims
//! are rounded by half its thickness, the side of a step as high as the rounds at its foot and
//! its top, the floor of a slot. The rounds meet in one edge there, whichever comes first, and
//! the face is gone.

use nurbix_brep::{
    boolean, chamfer_edges, draft_extrude, extrude, fillet_chain, fillet_edges, shell_body,
    tangent_chain, tessellate_part, Edge, FilletError, Frame, Part, Profile, Surface, TessParams,
};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::f64::consts::PI;

/// What a round of radius 1 takes along an edge of length 1, and how deep the middle of it lies.
const K: f64 = 1.0 - PI / 4.0;
const DEEP: f64 = (5.0 / 6.0 - PI / 4.0) / K;

fn block(p: &Profile, x: f64, y: f64, z: f64, height: f64) -> Part {
    let up = Vec3::new(0.0, 0.0, 1.0);
    let at = Frame::new(Vec3::new(x, y, z), up, Vec3::new(1.0, 0.0, 0.0));
    extrude(p, &at, height).unwrap()
}

fn rounded(w: f64, h: f64, r: f64) -> Profile {
    Profile::rounded_rectangle(w, h, r)
}

/// The edge at the height of `at` that runs through it, with those it runs on into smoothly, and
/// all of its outline at that height if `whole`.
fn rim(part: &Part, at: [f64; 3], whole: bool) -> Vec<usize> {
    let all = part.edges();
    let at = Vec3::new(at[0], at[1], at[2]);
    let level = |e: &Edge| e.polyline(0.05).iter().all(|q| (q.z - at.z).abs() < 1e-6);
    let through = |e: &Edge| {
        e.polyline(0.01).windows(2).any(|w| {
            let d = w[1] - w[0];
            let t = ((at - w[0]).dot(d) / d.dot(d)).clamp(0.0, 1.0);
            (w[0] + d * t - at).length() < 1e-6
        })
    };
    let first = all
        .iter()
        .position(|e| level(e) && through(e))
        .expect("an edge there");
    let mut own = tangent_chain(part, first);
    let touch = |a: usize, b: usize| {
        let ends = |i: usize| [all[i].start, all[i].end];
        let near = |v: &Vec3| ends(b).iter().any(|w| (*v - *w).length() < 1e-6);
        ends(a).iter().any(near)
    };
    let next = |own: &[usize]| {
        (0..all.len())
            .filter(|k| !own.contains(k) && level(&all[*k]))
            .find(|&k| own.iter().any(|&o| touch(o, k)))
    };
    while let Some(k) = next(&own).filter(|_| whole) {
        own.push(k);
    }
    own
}

fn made(part: &Part, own: &[usize], size: f64, bevel: bool) -> Result<Part, FilletError> {
    let chain = tangent_chain(part, own[0]);
    match (chain.len() == own.len(), bevel) {
        (true, _) => fillet_chain(part, own[0], size, bevel),
        (_, true) => chamfer_edges(part, own, size),
        (_, false) => fillet_edges(part, own, size),
    }
}

fn volume(part: &Part) -> f64 {
    let fine = TessParams {
        deflection: 5e-4,
        max_angle: 0.03,
        refine: true,
    };
    let (mut m, rep) = tessellate_part(part, &fine);
    m.weld(1e-6);
    assert!(m.is_watertight() && rep.failed_faces == 0);
    m.signed_volume()
}

/// No edge beside its faces.
fn edges_lie_on_their_faces(part: &Part) {
    for f in &part.faces {
        for c in f.loops.iter().flat_map(|l| &l.coedges) {
            let (a, b) = c.edge.range();
            for i in 0..=16 {
                let p = c.edge.curve.point(a + (b - a) * i as f64 / 16.0);
                let (u, v) = f.surface.inverse(p, None);
                assert!((f.surface.point(u, v) - p).length() < 1e-9);
            }
        }
    }
}

/// A place on a rim, and whether all of its outline is meant.
type Rim = ([f64; 3], bool);

/// The rims of `part` rounded and bevelled at once and one after the other, either first: `more`
/// faces than before each time, and `[round, bevel]` more in volume.
fn all_ways(name: &str, part: &Part, size: f64, rims: &[Rim], more: isize, want: [f64; 2]) {
    let before = volume(part);
    for (bevel, want) in [(false, want[0]), (true, want[1])] {
        let step = |p: &Part, (at, whole): Rim| made(p, &rim(p, at, whole), size, bevel);
        let own: Vec<usize> = (rims.iter())
            .flat_map(|(at, whole)| rim(part, *at, *whole))
            .collect();
        let at_once = match bevel {
            true => chamfer_edges(part, &own, size),
            false => fillet_edges(part, &own, size),
        };
        let mut ways = vec![("at once", at_once)];
        if let [a, b] = *rims {
            ways.push((
                "one after the other",
                step(part, a).and_then(|p| step(&p, b)),
            ));
            ways.push(("the other first", step(part, b).and_then(|p| step(&p, a))));
        }
        for (how, out) in ways {
            let what = format!("{name}, bevel {bevel}, {how}");
            let out = out.unwrap_or_else(|e| panic!("{what}: {e:?}"));
            let change = volume(&out) - before;
            let slack = 0.003 * want.abs() + 0.01;
            assert!((change - want).abs() < slack, "{what}: {change} for {want}");
            let faces = out.faces.len() as isize - part.faces.len() as isize;
            assert_eq!(faces, more, "{what}");
            edges_lie_on_their_faces(&out);
        }
    }
}

#[test]
fn both_rims_of_a_wall_are_rounded_by_half_its_thickness() {
    // (inside, the round takes more the deeper it lies, outside less: along one middle line they
    // even out)
    for (outer, inner) in [(3.0, 1.0), (0.0, 0.0)] {
        let cup = boolean(
            &block(&rounded(20.0, 14.0, outer), 0.0, 0.0, 0.0, 10.0),
            &block(&rounded(16.0, 10.0, inner), 2.0, 2.0, 2.0, 20.0),
            BoolOp::Subtract,
        )
        .unwrap();
        let around = 68.0 - 8.0 * outer + 52.0 - 8.0 * inner + 2.0 * PI * (outer + inner);
        let sides = if outer > 0.0 { 16 } else { 8 };
        let rims = [([10.0, 0.0, 10.0], true), ([10.0, 2.0, 10.0], true)];
        let want = [-K * around, -0.5 * around];
        all_ways("wall", &cup, 1.0, &rims, sides - 1, want);
    }
}

#[test]
fn a_low_boss_is_rounded_at_its_foot_and_its_top() {
    let plate = block(&rounded(30.0, 24.0, 0.0), 0.0, 0.0, 0.0, 10.0);
    // (what the foot has more in its corners than the top)
    let round = 4.0 * PI * DEEP * K;
    let bevel = 4.0 * PI / 6.0;
    let sharp = |deep: f64, k: f64| 16.0 * deep * k;
    for (corner, sides, want) in [
        (3.0, 8, [round, bevel]),
        (0.0, 4, [sharp(DEEP, K), sharp(1.0 / 3.0, 0.5)]),
    ] {
        let boss = block(&rounded(18.0, 12.0, corner), 5.0, 6.0, 10.0, 2.0);
        let part = boolean(&plate, &boss, BoolOp::Union).unwrap();
        let rims = [([14.0, 6.0, 10.0], true), ([14.0, 6.0, 12.0], true)];
        all_ways("boss", &part, 1.0, &rims, sides, want);
    }
}

#[test]
fn a_slot_has_a_round_floor_and_a_key_a_round_top() {
    let plate = block(&rounded(30.0, 24.0, 0.0), 0.0, 0.0, 0.0, 10.0);
    let slot = Profile::slot(18.0, 4.0);
    let round = 4.0 * K * (28.0 + 4.0 * PI * (1.0 - DEEP));
    let bevel = 2.0 * (28.0 + 4.0 * PI * (2.0 / 3.0));
    let cut = block(&slot, 5.0, 6.0, 5.0, 20.0);
    let part = boolean(&plate, &cut, BoolOp::Subtract).unwrap();
    let floor = [([14.0, 6.0, 5.0], true)];
    all_ways("slot", &part, 2.0, &floor, 3, [round, bevel]);
    let key = |height: f64| {
        let key = block(&slot, 5.0, 6.0, 10.0, height);
        boolean(&plate, &key, BoolOp::Union).unwrap()
    };
    let top = [([14.0, 6.0, 15.0], true)];
    all_ways("key", &key(5.0), 2.0, &top, 3, [-round, -bevel]);
    // (foot and top, where nothing is left of the sides either)
    let more = [32.0 * PI * DEEP * K, 16.0 * PI / 3.0];
    let rims = [([14.0, 6.0, 10.0], true), ([14.0, 6.0, 14.0], true)];
    all_ways("low key", &key(4.0), 2.0, &rims, 3, more);
}

#[test]
fn a_wall_used_up_along_one_stretch_stays_beside_it() {
    let plate = block(&rounded(30.0, 24.0, 0.0), 0.0, 0.0, 0.0, 10.0);
    for (corner, sides) in [(0.0, 4), (1.0, 8), (3.0, 8)] {
        let cut = block(&rounded(18.0, 12.0, corner), 5.0, 6.0, 5.0, 20.0);
        let part = boolean(&plate, &cut, BoolOp::Subtract).unwrap();
        let rims = [([14.0, 6.0, 10.0], true), ([14.0, 0.0, 10.0], false)];
        // (sharp corners reach out in mitres, round ones round their axes)
        let around = |deep: f64| match corner {
            0.0 => 90.0 + 8.0 * deep,
            _ => 90.0 - 8.0 * corner + 2.0 * PI * (corner + deep),
        };
        let want = [-9.0 * K * around(3.0 * DEEP), -4.5 * around(1.0)];
        all_ways("pocket", &part, 3.0, &rims, sides + 1, want);
    }
}

/// What a round (or a bevel) of `size` round the top of a post takes, whose section is `area`
/// large as far inside its outline as told.
fn off_the_top(area: &dyn Fn(f64) -> f64, size: f64, bevel: bool) -> f64 {
    let n = 20_000;
    let taken = |i: usize| {
        let down = size * (i as f64 + 0.5) / n as f64;
        let inside = match bevel {
            true => size - down,
            false => size - (size * size - (size - down).powi(2)).sqrt(),
        };
        area(0.0) - area(inside)
    };
    (0..n).map(taken).sum::<f64>() * size / n as f64
}

#[test]
fn a_post_comes_to_a_point_and_a_block_to_a_ridge() {
    let plate = block(&rounded(30.0, 24.0, 0.0), 0.0, 0.0, 0.0, 10.0);
    for (long, corner) in [(4.0, 1.0), (4.0, 0.5), (18.0, 1.0), (18.0, 0.5)] {
        let outline = rounded(long, 4.0, corner);
        // (past its corners' axes a rounded rectangle has sharp ones)
        let area = |d: f64| {
            (long - 2.0 * d) * (4.0 - 2.0 * d) - (4.0 - PI) * (corner - d).max(0.0).powi(2)
        };
        let want = [false, true].map(|bevel| off_the_top(&area, 2.0, bevel));
        let post = boolean(&plate, &block(&outline, 5.0, 6.0, 10.0, 5.0), BoolOp::Union).unwrap();
        let top = [([7.0, 6.0, 15.0], true)];
        all_ways("post", &post, 2.0, &top, 7, want.map(|w| -w));
        let cut = block(&outline, 5.0, 6.0, 5.0, 20.0);
        let pocket = boolean(&plate, &cut, BoolOp::Subtract).unwrap();
        let floor = [([7.0, 6.0, 5.0], true)];
        all_ways("pocket", &pocket, 2.0, &floor, 7, want);
    }
}

/// The wall of a drafted cup, whose sides lean: the ball touches the one farther from its rim than
/// the other.
#[test]
fn both_rims_of_a_leaning_wall_are_rounded() {
    let lean = 3f64.to_radians();
    let level = Frame::world();
    let inner = Frame::new(Vec3::new(2.0, 2.0, 0.0), level.z, level.x);
    let cup = boolean(
        &draft_extrude(&rounded(20.0, 14.0, 3.0), &level, 10.0, -lean).unwrap(),
        &draft_extrude(&rounded(16.0, 10.0, 1.0), &inner, 10.0, -lean).unwrap(),
        BoolOp::Subtract,
    )
    .unwrap();
    let leg = |lean: f64| 1.0 / (PI / 4.0 + 0.5 * lean).tan();
    let r = 2.0 / (leg(lean) + leg(-lean));
    let out = 10.0 * lean.tan();
    let rims = [[10.0, -out, 10.0], [10.0, 2.0 - out, 10.0]].map(|at| (at, true));
    let own: Vec<usize> = rims
        .iter()
        .flat_map(|(at, _)| rim(&cup, *at, true))
        .collect();
    let both = fillet_edges(&cup, &own, r).unwrap();
    for order in [[0, 1], [1, 0]] {
        let step = |p: &Part, k: usize| made(p, &rim(p, rims[k].0, true), r, false).unwrap();
        let after = step(&step(&cup, order[0]), order[1]);
        assert!((volume(&after) - volume(&both)).abs() < 1e-3);
        assert_eq!(after.faces.len(), both.faces.len());
    }
    assert_eq!(both.faces.len(), cup.faces.len() + 15);
    edges_lie_on_their_faces(&both);
    let exact = |s: &Surface| !matches!(s, Surface::Nurbs(_) | Surface::Mesh(_));
    assert!(both.faces.iter().all(|f| exact(&f.surface)));
}

/// A cup whose wall is as thick as its corners are round has sharp ones inside: the round of the
/// one rim runs into that of the other there. It comes out in one order only.
#[test]
fn both_rims_of_a_wall_with_sharp_corners_inside_are_rounded() {
    let box_ = block(&rounded(20.0, 14.0, 3.0), 0.0, 0.0, 0.0, 10.0);
    let top = |f: &nurbix_brep::Face| f.loops[0].polyline(0.1).iter().all(|p| p.z > 9.99);
    let open = box_.faces.iter().position(top).unwrap();
    let cup = shell_body(&box_, 3.0, &[open]).unwrap();
    let rims = [[10.0, 0.0, 10.0], [10.0, 3.0, 10.0]];
    let own: Vec<usize> = rims.iter().flat_map(|at| rim(&cup, *at, true)).collect();
    let out = fillet_edges(&cup, &own, 1.5).unwrap();
    edges_lie_on_their_faces(&out);
    // (along the straight sides both take all of a round; in the corners what both reach goes once)
    let (all, sides) = (48.0 + 44.0 + 6.0 * PI, 44.0 + 44.0);
    let taken = volume(&cup) - volume(&out);
    assert!(
        taken < 2.25 * K * all && taken > 2.25 * K * sides,
        "{taken}"
    );
}

/// The colours stay with their faces where one between them goes.
#[test]
fn colours_stay_where_a_face_goes() {
    let mut cup = boolean(
        &block(&rounded(20.0, 14.0, 3.0), 0.0, 0.0, 0.0, 10.0),
        &block(&rounded(16.0, 10.0, 1.0), 2.0, 2.0, 2.0, 20.0),
        BoolOp::Subtract,
    )
    .unwrap();
    let colour = |f: &nurbix_brep::Face| {
        let at = f.loops[0].coedges[0].edge.start;
        let flat = matches!(f.surface, Surface::Plane(_));
        let level = |z: f64| {
            f.loops[0]
                .polyline(0.1)
                .iter()
                .all(|p| (p.z - z).abs() < 1e-9)
        };
        (flat && level(0.0))
            .then_some([1.0, 0.0, 0.0])
            .or((flat && level(2.0)).then_some([0.0, 1.0, 0.0]))
            .or((flat && !level(at.z)).then_some([0.0, 0.0, 1.0]))
    };
    cup.face_colors = cup.faces.iter().map(colour).collect();
    let outer = fillet_chain(&cup, rim(&cup, [10.0, 0.0, 10.0], false)[0], 1.0, false).unwrap();
    let inner = rim(&outer, [10.0, 2.0, 10.0], false)[0];
    let out = fillet_chain(&outer, inner, 1.0, false).unwrap();
    for (i, f) in out.faces.iter().enumerate() {
        let own = out.face_colors.get(i).copied().flatten();
        assert_eq!(own, colour(f), "face {i}");
    }
}
