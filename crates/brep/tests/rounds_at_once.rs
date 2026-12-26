//! Every edge of a solid rounded in one step, against volumes worked out by hand, and the same
//! rounds with the faces' curvature running on into them.

use nurbix_brep::primitives::{box_part, cylinder_part};
use nurbix_brep::profile::{extrude_local, Loop2, Profile, Seg2};
use nurbix_brep::{
    boolean, continuity, fillet_edges, fillet_edges_smooth, mass_props, tessellate_part,
    FilletError, Part, TessParams, Xform,
};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, PI};
use std::sync::Arc;

/// The volume of a solid whose every edge lies between two faces, one way round in each, and
/// whose mesh is closed.
fn volume(p: &Part) -> f64 {
    let mut uses: HashMap<_, Vec<bool>> = HashMap::new();
    for c in p
        .faces
        .iter()
        .flat_map(|f| &f.loops)
        .flat_map(|l| &l.coedges)
    {
        uses.entry(Arc::as_ptr(&c.edge))
            .or_default()
            .push(c.forward);
    }
    let odd = |u: &&Vec<bool>| u.len() != 2 || u[0] == u[1];
    assert_eq!(
        uses.values().filter(odd).count(),
        0,
        "open or crossed edges"
    );
    let (mesh, tags) = {
        let (mesh, tags, rep) = nurbix_brep::tessellate_part_healed(p, &TessParams::for_part(p));
        assert_eq!(rep.failed_faces, 0);
        (mesh, tags)
    };
    let mut whole = tessellate_part(p, &TessParams::for_part(p)).0;
    whole.weld(1e-5);
    assert!(whole.is_watertight());
    mass_props(p, &mesh, &tags).volume
}

/// How many edges of `p` lie between faces that touch without the same curvature.
fn kinks(p: &Part) -> usize {
    let joins = continuity::joins(p, 5.0);
    let kink = |r: &continuity::ContinuityReport| r.curvature > 0.02 || r.angle_deg > 0.02;
    joins.iter().filter(|(_, j)| kink(&j.report)).count()
}

fn all(p: &Part) -> Vec<usize> {
    (0..p.edges().len()).collect()
}

fn edges_where(p: &Part, on: impl Fn(Vec3) -> bool) -> Vec<usize> {
    let edges = p.edges();
    let both = |i: &usize| on(edges[*i].start) && on(edges[*i].end);
    (0..edges.len()).filter(both).collect()
}

fn moved(p: Part, x: f64, y: f64, z: f64) -> Part {
    p.transformed(&Xform::translation(Vec3::new(x, y, z)))
}

fn prism(segs: Vec<Seg2>, height: f64) -> Part {
    let outer = Loop2 { segs };
    let holes = vec![];
    extrude_local(&Profile { outer, holes }, height).unwrap()
}

/// What a rim round of radius `r` takes from a prism over a smooth outline `length` long: at a
/// depth where the ball stands `x` in from the wall, `length * x - PI * x * x` of the section.
fn rim(length: f64, r: f64) -> f64 {
    length * r * r * (1.0 - PI / 4.0) - PI * r.powi(3) * (5.0 / 3.0 - FRAC_PI_2)
}

/// An outline's area and length with its corners rounded by `r`: each turns by the angle given,
/// a hollow one by less than nothing.
fn eased(area: f64, length: f64, r: f64, turns: &[f64]) -> (f64, f64) {
    turns.iter().fold((area, length), |(a, l), t| {
        let (cut, arc) = (r * (t.abs() / 2.0).tan(), r * t.abs());
        (
            a - t.signum() * r * (cut - arc / 2.0),
            l - (2.0 * cut - arc),
        )
    })
}

/// `p`, a prism of this section and height, with every edge rounded by `r`.
fn check(what: &str, p: &Part, section: (f64, f64), height: f64, r: f64, turns: &[f64]) -> Part {
    let (area, length) = eased(section.0, section.1, r, turns);
    let want = area * height - 2.0 * rim(length, r);
    let made = fillet_edges(p, &all(p), r).unwrap_or_else(|e| panic!("{what}: {e}"));
    let got = volume(&made);
    assert!(
        (got - want).abs() < 1e-6 * want,
        "{what}: {got}, not {want}"
    );
    made
}

#[test]
fn prisms_rounded_all_over_have_the_volume_worked_out_by_hand() {
    let square = [FRAC_PI_2; 4];
    let b = box_part(30.0, 20.0, 15.0);
    let made = check("box", &b, (600.0, 100.0), 15.0, 3.0, &square);
    assert_eq!(made.faces.len(), 26);
    // an L: five corners out and one in
    let cut = moved(box_part(20.0, 20.0, 40.0), 20.0, 20.0, -10.0);
    let l = boolean(&box_part(40.0, 40.0, 10.0), &cut, BoolOp::Subtract).unwrap();
    let mut turns = [FRAC_PI_2; 6];
    turns[5] = -FRAC_PI_2;
    let made = check("L", &l, (1200.0, 160.0), 10.0, 2.0, &turns);
    assert_eq!(made.faces.len(), 38);
    // corners that are not square
    let at = |i: usize| {
        let a = i as f64 * PI / 3.0;
        [20.0 * a.cos(), 20.0 * a.sin()]
    };
    let side = |i: usize| Seg2::Line {
        a: at(i),
        b: at((i + 1) % 6),
    };
    let hexagon = prism((0..6).map(side).collect(), 12.0);
    let area = 600.0 * 3f64.sqrt();
    let turns = [PI / 3.0; 6];
    let made = check("hexagon", &hexagon, (area, 120.0), 12.0, 2.0, &turns);
    assert_eq!(made.faces.len(), 38);
    // a round end the flat walls run on into
    let slot = prism(slot(), 12.0);
    let section = (200.0 + 12.5 * PI, 50.0 + 5.0 * PI);
    check("slot", &slot, section, 12.0, 2.0, &square[..2]);
}

fn slot() -> Vec<Seg2> {
    let line = |a, b| Seg2::Line { a, b };
    let end = Seg2::Arc {
        center: [20.0, 5.0],
        r: 5.0,
        a0: -FRAC_PI_2,
        a1: FRAC_PI_2,
    };
    vec![
        line([0.0, 0.0], [20.0, 0.0]),
        end,
        line([20.0, 10.0], [0.0, 10.0]),
        line([0.0, 10.0], [0.0, 0.0]),
    ]
}

/// A block with a square pocket.
fn pocket() -> Part {
    let hole = moved(box_part(20.0, 20.0, 20.0), 10.0, 10.0, 8.0);
    boolean(&box_part(40.0, 40.0, 20.0), &hole, BoolOp::Subtract).unwrap()
}

#[test]
fn a_pocket_is_rounded_inside_and_all_over() {
    let r = 2.0;
    let p = pocket();
    let inside = |v: Vec3| v.x > 5.0 && v.x < 35.0 && v.y > 5.0 && v.y < 35.0;
    let (area, length) = eased(400.0, 80.0, r, &[FRAC_PI_2; 4]);
    let hollow = area * 12.0 - rim(length, r);
    let upright: Vec<usize> = edges_where(&p, inside);
    let edges = p.edges();
    // the floor and the corners, the rim on top left sharp
    let top = |i: &usize| edges[*i].start.z > 19.0 && edges[*i].end.z > 19.0;
    let low: Vec<usize> = upright.iter().copied().filter(|i| !top(i)).collect();
    let got = volume(&fillet_edges(&p, &low, r).unwrap());
    let want = 32000.0 - hollow;
    assert!((got - want).abs() < 1e-6 * want, "{got}, not {want}");
    // the rim runs on round the hollow corners' rounds, the ball outside of the outline
    let (outer, around) = eased(1600.0, 160.0, r, &[FRAC_PI_2; 4]);
    let up = length * r * r * (1.0 - PI / 4.0) + PI * r.powi(3) * (5.0 / 3.0 - FRAC_PI_2);
    let want = outer * 20.0 - 2.0 * rim(around, r) - hollow - up;
    let made = fillet_edges(&p, &all(&p), r).unwrap();
    let got = volume(&made);
    assert!((got - want).abs() < 1e-6 * want, "{got}, not {want}");
}

#[test]
fn curvature_runs_on_into_the_rounds_of_every_corner() {
    let step = {
        let up = moved(box_part(20.0, 20.0, 10.0), 10.0, 10.0, 10.0);
        boolean(&box_part(40.0, 40.0, 10.0), &up, BoolOp::Union).unwrap()
    };
    let b = box_part(30.0, 20.0, 15.0);
    let rim_of_box = edges_where(&b, |v| v.z > 14.0);
    let cases = [
        ("box", b.clone(), all(&b), 3.0),
        ("the top of a box", b, rim_of_box, 3.0),
        ("pocket", pocket(), all(&pocket()), 2.0),
        ("boss", step.clone(), all(&step), 2.0),
    ];
    for (what, p, edges, r) in cases {
        let ball = fillet_edges(&p, &edges, r).unwrap();
        assert!(kinks(&ball) > 0, "{what}: arcs do not run on");
        let made = fillet_edges_smooth(&p, &edges, r).unwrap_or_else(|e| panic!("{what}: {e}"));
        assert_eq!(kinks(&made), 0, "{what}");
        assert_eq!(made.faces.len(), ball.faces.len(), "{what}");
        volume(&made);
    }
}

#[test]
fn a_curvature_continuous_round_lies_between_the_edge_and_the_arc() {
    let b = box_part(30.0, 20.0, 15.0);
    let one = edges_where(&b, |v| v.y < 1.0 && v.z > 14.0);
    let sharp = volume(&b);
    let ball = volume(&fillet_edges(&b, &one, 3.0).unwrap());
    let smooth = volume(&fillet_edges_smooth(&b, &one, 3.0).unwrap());
    assert!(ball < smooth && smooth < sharp, "{ball} {smooth} {sharp}");
    // the rim of a cylinder: the wall's own curvature is met, not a flat one's
    let c = cylinder_part(10.0, 20.0);
    let rim = edges_where(&c, |v| v.z > 19.0);
    let made = fillet_edges_smooth(&c, &rim, 2.0).unwrap();
    assert_eq!(kinks(&made), 0);
    volume(&made);
}

#[test]
fn what_cannot_be_made_smooth_is_told() {
    // nothing rounded: no edge to make smooth
    let b = box_part(30.0, 20.0, 15.0);
    let r = fillet_edges_smooth(&b, &[0], 50.0);
    assert!(matches!(r, Err(FilletError::BadSize)), "{r:?}");
}

/// A plate 40 by 30 by 12 with its upright corners rounded by 2, its rim rounded by as much and by
/// more with the walls' curvature running on: past the corners' axes the long pieces meet. Its
/// volume against the outline moved in slice by slice, as a round along one edge of a box has it;
/// and a drill as wide as the corners, which comes up to them along their borders, takes out and
/// leaves what it should.
#[test]
fn curvature_runs_on_past_corners_narrower_than_the_round() {
    let (w, h, high, r) = (40.0, 30.0, 12.0, 2.0);
    let sharp = box_part(w, h, high);
    let upright = |e: &Arc<nurbix_brep::Edge>| (e.end.z - e.start.z).abs() > 1.0;
    let up: Vec<usize> = (0..12).filter(|&i| upright(&sharp.edges()[i])).collect();
    let plate = fillet_edges(&sharp, &up, r).unwrap();
    let rim = edges_where(&plate, |v| v.z > high - 1e-9);
    let area = |l: f64| {
        (w - 2.0 * l) * (h - 2.0 * l) - 4.0 * f64::max(r - l, 0.0).powi(2) * (1.0 - PI / 4.0)
    };
    for size in [1.0, 2.0, 3.0, 5.0] {
        // how far in from the wall a round is at a depth below the top: the end of one along the
        // edge of a box
        let one = edges_where(&sharp, |v| v.y < 1e-9 && v.z > high - 1e-9);
        let one = fillet_edges_smooth(&sharp, &one, size).unwrap();
        let ends = one.edges();
        let end = ends
            .iter()
            .find(|e| matches!(e.curve, nurbix_brep::Curve::Nurbs(_)) && e.start.x < 1e-9)
            .unwrap();
        let (ta, tb) = end.range();
        let at = |k: usize| end.curve.point(ta + (tb - ta) * k as f64 / 4000.0);
        let slice = |k: usize| {
            let (p, q) = (at(k), at(k + 1));
            area(0.5 * (p.y + q.y)) * (q.z - p.z).abs()
        };
        let want = (0..4000).map(slice).sum::<f64>() + area(0.0) * (high - size);

        let part = fillet_edges_smooth(&plate, &rim, size).unwrap();
        let ball = fillet_edges(&plate, &rim, size).unwrap();
        // (the plate's own corners' arcs do kink into its sides: only the borders are asked)
        let borders = |p: &Part| {
            let edges = p.edges();
            let level = |i: usize| (edges[i].start.z - edges[i].end.z).abs() < 1e-9;
            let joins = continuity::joins(p, 5.0);
            let all: Vec<_> = joins.iter().filter(|(i, _)| level(*i)).collect();
            let kink =
                |j: &continuity::Join| j.report.curvature > 0.02 || j.report.angle_deg > 0.02;
            (all.len(), all.iter().filter(|(_, j)| kink(j)).count())
        };
        assert_eq!(borders(&part), (borders(&ball).0, 0), "{size}");
        assert!(borders(&part).0 >= 12 && borders(&ball).1 > 0, "{size}");
        assert_eq!(part.faces.len(), ball.faces.len(), "{size}");
        let got = volume(&part);
        assert!(
            (got - want).abs() < 1e-5 * want,
            "{size}: {got}, not {want}"
        );
        for p in [part, ball] {
            let drill = moved(cylinder_part(r, 20.0), 0.0, 0.0, -4.0);
            let [left, out] =
                [BoolOp::Subtract, BoolOp::Intersect].map(|op| boolean(&p, &drill, op).unwrap());
            for q in [&left, &out] {
                let bits =
                    |e: &Arc<nurbix_brep::Edge>| matches!(e.curve, nurbix_brep::Curve::Polyline(_));
                assert!(!q.edges().iter().any(bits), "{size}: made of triangles");
            }
            let (whole, sum) = (volume(&p), volume(&left) + volume(&out));
            assert!(
                (whole - sum).abs() < 1e-5 * whole,
                "{size}: {sum}, not {whole}"
            );
        }
    }
}

/// The solids with such rounds are hollowed with even walls and exact faces: the moved rounds of the
/// corners come together in points of their own.
#[test]
fn curvature_continuous_rounds_past_narrow_corners_are_hollowed() {
    let (w, h, high, r) = (40.0, 30.0, 12.0, 2.0);
    let sharp = box_part(w, h, high);
    let upright = |e: &Arc<nurbix_brep::Edge>| (e.end.z - e.start.z).abs() > 1.0;
    let up: Vec<usize> = (0..12).filter(|&i| upright(&sharp.edges()[i])).collect();
    let plate = fillet_edges(&sharp, &up, r).unwrap();
    let rim = edges_where(&plate, |v| v.z > high - 1e-9);
    let area = |l: f64| {
        (w - 2.0 * l) * (h - 2.0 * l) - 4.0 * f64::max(r - l, 0.0).powi(2) * (1.0 - PI / 4.0)
    };
    // (the last one bends more tightly in its middle than the wall is thick: an edge inside)
    for (size, t) in [(2.0, 0.6), (3.0, 0.6), (5.0, 0.6), (0.8, 0.6)] {
        // the cavity in slices: at each height it is as far in as the furthest of the round's
        // tangents, moved in by the wall, is there
        let one = edges_where(&sharp, |v| v.y < 1e-9 && v.z > high - 1e-9);
        let one = fillet_edges_smooth(&sharp, &one, size).unwrap();
        let ends = one.edges();
        let end = ends
            .iter()
            .find(|e| matches!(e.curve, nurbix_brep::Curve::Nurbs(_)) && e.start.x < 1e-9)
            .unwrap();
        let (ta, tb) = end.range();
        let tangents: Vec<[f64; 3]> = (1..1000)
            .map(|k| {
                let x = ta + (tb - ta) * k as f64 / 1000.0;
                let (p, d) = (end.curve.point(x), end.curve.tangent(x));
                let n = [d.z.abs() / d.length(), d.y.abs() / d.length()];
                [p.y + n[0] * t, p.z - n[1] * t, n[1] / n[0]]
            })
            .filter(|l| l[2] < 1e6)
            .collect();
        let slices = 4000;
        let thin = (high - 2.0 * t) / slices as f64;
        let slice = |k: usize| {
            let z = t + thin * (k as f64 + 0.5);
            let far = tangents.iter().map(|l| l[0] + (z - l[1]) * l[2]);
            area(far.fold(t, f64::max)) * thin
        };
        let hollow = (0..slices).map(slice).sum::<f64>();

        let part = fillet_edges_smooth(&plate, &rim, size).unwrap();
        let shell = nurbix_brep::shell_body(&part, t, &[]).unwrap();
        assert!(!nurbix_brep::shell_is_uneven(&part, t, &[]), "{size}");
        let bits = |f: &nurbix_brep::Face| matches!(f.surface, nurbix_brep::Surface::Mesh(_));
        assert!(!shell.faces.iter().any(bits), "{size}: made of triangles");
        let got = volume(&part) - volume(&shell);
        assert!(
            (got - hollow).abs() < 1e-4 * hollow,
            "{size}: {got}, not {hollow}"
        );
    }
}
