use super::*;

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-6
}

/// Axis-aligned rectangle from four corner points and lines.
fn rectangle(s: &mut Sketch, w: f64, h: f64) -> [Pt; 4] {
    // deliberately skewed start so the solver has real work to do
    let p = [
        s.add_point(0.1, -0.2),
        s.add_point(w * 0.8, 0.3),
        s.add_point(w * 1.1, h * 0.9),
        s.add_point(-0.3, h * 1.2),
    ];
    let l: Vec<Line> = (0..4).map(|i| s.add_line(p[i], p[(i + 1) % 4])).collect();
    let _ = l;
    s.add_constraint(Constraint::Horizontal(p[0], p[1]));
    s.add_constraint(Constraint::Vertical(p[1], p[2]));
    s.add_constraint(Constraint::Horizontal(p[2], p[3]));
    s.add_constraint(Constraint::Vertical(p[3], p[0]));
    p
}

#[test]
fn dimensioned_rectangle_is_fully_constrained() {
    let mut s = Sketch::new();
    let p = rectangle(&mut s, 4.0, 3.0);
    s.add_constraint(Constraint::Fixed(p[0], [1.0, 2.0]));
    s.add_constraint(Constraint::HorizontalDistance(p[0], p[1], 4.0));
    s.add_constraint(Constraint::VerticalDistance(p[1], p[2], 3.0));
    assert!(s.solve().is_solved());
    for (pt, e) in p
        .iter()
        .zip([[1.0, 2.0], [5.0, 2.0], [5.0, 5.0], [1.0, 5.0]])
    {
        let v = s.point(*pt);
        assert!(close(v[0], e[0]) && close(v[1], e[1]), "{v:?} vs {e:?}");
    }
    assert_eq!(s.dof().0, 0);
}

#[test]
fn dof_counts_decrease_with_constraints() {
    let mut s = Sketch::new();
    let a = s.add_point(0.0, 0.0);
    let b = s.add_point(3.0, 1.0);
    s.add_line(a, b);
    assert_eq!(s.dof().0, 4);
    s.add_constraint(Constraint::Fixed(a, [0.0, 0.0]));
    assert_eq!(s.dof().0, 2);
    s.add_constraint(Constraint::Distance(a, b, 5.0));
    assert!(s.solve().is_solved());
    assert_eq!(s.dof().0, 1); // can still rotate about a
    s.add_constraint(Constraint::Horizontal(a, b));
    assert!(s.solve().is_solved());
    assert_eq!(s.dof().0, 0);
    let v = s.point(b);
    assert!(close(v[0].abs(), 5.0) && close(v[1], 0.0));
}

#[test]
fn three_four_five_triangle_is_right_angled() {
    let mut s = Sketch::new();
    let (a, b, c) = (
        s.add_point(0.0, 0.0),
        s.add_point(2.5, 0.2),
        s.add_point(0.5, 2.0),
    );
    s.add_constraint(Constraint::Fixed(a, [0.0, 0.0]));
    s.add_constraint(Constraint::Horizontal(a, b));
    s.add_constraint(Constraint::Distance(a, b, 4.0));
    s.add_constraint(Constraint::Distance(a, c, 3.0));
    s.add_constraint(Constraint::Distance(b, c, 5.0));
    assert!(s.solve().is_solved());
    let (pb, pc) = (s.point(b), s.point(c));
    assert!(
        close(pb[0], 4.0) && close(pc[0], 0.0) && close(pc[1].abs(), 3.0),
        "{pb:?} {pc:?}"
    );
}

#[test]
fn conflicting_constraints_are_reported() {
    let mut s = Sketch::new();
    let (a, b) = (s.add_point(0.0, 0.0), s.add_point(1.0, 0.0));
    s.add_constraint(Constraint::Fixed(a, [0.0, 0.0]));
    s.add_constraint(Constraint::Fixed(b, [1.0, 0.0]));
    s.add_constraint(Constraint::Distance(a, b, 3.0));
    assert!(matches!(s.solve(), Status::Failed { residual } if residual > 0.5));
}

#[test]
fn redundant_constraints_are_detected_but_solvable() {
    let mut s = Sketch::new();
    let (a, b) = (s.add_point(0.0, 0.0), s.add_point(1.0, 0.1));
    s.add_constraint(Constraint::Fixed(a, [0.0, 0.0]));
    s.add_constraint(Constraint::Horizontal(a, b));
    s.add_constraint(Constraint::Horizontal(a, b));
    s.add_constraint(Constraint::Distance(a, b, 2.0));
    assert!(s.solve().is_solved());
    assert_eq!(s.dof(), (0, 1));
}

#[test]
fn tangent_perpendicular_parallel_angle_equal() {
    let mut s = Sketch::new();
    let (p0, p1) = (s.add_point(0.0, 0.0), s.add_point(5.0, 0.4));
    let base = s.add_line(p0, p1);
    let (q0, q1) = (s.add_point(1.0, 1.0), s.add_point(4.0, 3.0));
    let top = s.add_line(q0, q1);
    let (r0, r1) = (s.add_point(2.0, 0.0), s.add_point(2.5, -4.0));
    let side = s.add_line(r0, r1);
    let ctr = s.add_point(3.0, 2.0);
    let circ = s.add_circle(ctr, 1.0);
    s.add_constraint(Constraint::Fixed(p0, [0.0, 0.0]));
    s.add_constraint(Constraint::Horizontal(p0, p1));
    s.add_constraint(Constraint::Distance(p0, p1, 6.0));
    s.add_constraint(Constraint::Parallel(top, base));
    s.add_constraint(Constraint::Perpendicular(side, base));
    s.add_constraint(Constraint::Radius(circ, 1.5));
    s.add_constraint(Constraint::Tangent(base, circ));
    s.add_constraint(Constraint::PointOnLine(r0, base));
    s.add_constraint(Constraint::EqualLength(top, side));
    assert!(s.solve().is_solved());
    let (a, b) = (s.point(p0), s.point(p1));
    assert!(close(a[1], b[1]) && close(b[0], 6.0));
    // tangent: centre is 1.5 above the base line
    assert!(close(s.point(ctr)[1].abs(), 1.5));
    let (t0, t1) = (s.point(q0), s.point(q1));
    assert!(
        close(t0[1], t1[1]),
        "top is parallel to the horizontal base"
    );
    let (u0, u1) = (s.point(r0), s.point(r1));
    assert!(close(u0[0], u1[0]), "side is vertical");
    assert!(close(
        ((t1[0] - t0[0]).hypot(t1[1] - t0[1])).abs(),
        (u1[1] - u0[1]).abs()
    ));
}

#[test]
fn angle_symmetry_midpoint_concentric() {
    let mut s = Sketch::new();
    let o = s.add_point(0.0, 0.0);
    let (a, b) = (s.add_point(3.0, 0.2), s.add_point(1.0, 2.0));
    let l1 = s.add_line(o, a);
    let l2 = s.add_line(o, b);
    s.add_constraint(Constraint::Fixed(o, [0.0, 0.0]));
    s.add_constraint(Constraint::Horizontal(o, a));
    s.add_constraint(Constraint::Distance(o, a, 3.0));
    s.add_constraint(Constraint::Angle(l1, l2, 30f64.to_radians()));
    s.add_constraint(Constraint::Distance(o, b, 2.0));
    let m = s.add_point(0.5, 0.5);
    s.add_constraint(Constraint::Midpoint(m, l1));
    let (p, q) = (s.add_point(1.0, 4.0), s.add_point(2.0, -3.0));
    s.add_constraint(Constraint::Fixed(p, [1.0, 4.0]));
    s.add_constraint(Constraint::Symmetric(p, q, l1));
    let c1 = s.add_circle(o, 1.0);
    let z = s.add_point(2.0, 2.0);
    let c2 = s.add_circle(z, 2.0);
    s.add_constraint(Constraint::Concentric(c1, c2));
    s.add_constraint(Constraint::Radius(c1, 1.0));
    s.add_constraint(Constraint::Radius(c2, 2.0));
    let _ = s.solve();
    assert!(s.solve().is_solved());
    let pb = s.point(b);
    assert!(
        close(pb[0], 2.0 * 30f64.to_radians().cos()) && close(pb[1], 1.0),
        "{pb:?}"
    );
    assert!(close(s.point(m)[0], 1.5) && close(s.point(m)[1], 0.0));
    assert!(
        close(s.point(q)[0], 1.0) && close(s.point(q)[1], -4.0),
        "{:?}",
        s.point(q)
    );
    let (zo, oo) = (s.point(z), s.point(o));
    assert!(
        close(zo[0], oo[0]) && close(zo[1], oo[1]),
        "concentric circles pull their centres together"
    );
}

#[test]
fn dragging_keeps_constraints() {
    let mut s = Sketch::new();
    let p = rectangle(&mut s, 4.0, 3.0);
    s.add_constraint(Constraint::Fixed(p[0], [0.0, 0.0]));
    assert!(s.solve().is_solved());
    // drag the opposite corner: the rectangle must stay axis-aligned
    assert!(s.drag(p[2], [7.0, 5.0]).is_solved());
    let c = s.point(p[2]);
    assert!(close(c[0], 7.0) && close(c[1], 5.0));
    assert!(close(s.point(p[1])[0], 7.0) && close(s.point(p[1])[1], 0.0));
    assert!(close(s.point(p[3])[0], 0.0) && close(s.point(p[3])[1], 5.0));
    // dragging a fixed point to a different place conflicts and is rolled back
    let before = s.point(p[0]);
    assert!(!s.drag(p[0], [3.0, 3.0]).is_solved());
    assert_eq!(s.point(p[0]), before);
}

#[test]
fn arcs_stay_circular_and_support_radius_and_tangency() {
    let mut s = Sketch::new();
    let (c, a, b) = (
        s.add_point(0.0, 0.0),
        s.add_point(2.0, 0.1),
        s.add_point(0.3, 2.6),
    );
    let arc = s.add_arc(c, a, b);
    let (e, f) = (s.add_point(2.0, -3.0), s.add_point(2.0, 0.1));
    let _ = f;
    let line = s.add_line(e, a); // ends on the arc's start point
    s.add_constraint(Constraint::Fixed(c, [0.0, 0.0]));
    s.add_constraint(Constraint::ArcRadius(arc, 2.0));
    s.add_constraint(Constraint::Horizontal(c, a));
    s.add_constraint(Constraint::TangentArcLine(line, arc));
    s.add_constraint(Constraint::Distance(e, a, 3.0));
    assert!(s.solve().is_solved());
    let (pc, pa, pb) = (s.point(c), s.point(a), s.point(b));
    assert!(close(pa[0], 2.0) && close(pa[1], 0.0));
    // end point stays on the same circle without an explicit constraint
    assert!(close((pb[0] - pc[0]).hypot(pb[1] - pc[1]), 2.0));
    // tangent at (2,0) is vertical, so the line is vertical and 3 long
    let pe = s.point(e);
    assert!(close(pe[0], 2.0) && close(pe[1].abs(), 3.0), "{pe:?}");
    assert!(close(s.arc_radius(arc), 2.0));
    // a free arc has 5 degrees of freedom (centre, start and end minus the equal-radius link)
    let mut free = Sketch::new();
    let (c, a, b) = (
        free.add_point(0.0, 0.0),
        free.add_point(1.0, 0.0),
        free.add_point(0.0, 1.0),
    );
    free.add_arc(c, a, b);
    assert_eq!(free.dof().0, 5);
}

#[test]
fn construction_flags_stay_with_their_entities() {
    let mut sk = Sketch::new();
    let (a, b) = (sk.add_point(0.0, 0.0), sk.add_point(1.0, 0.0));
    let l = sk.add_line(a, b);
    let c = sk.add_circle(a, 2.0);
    assert!(!sk.is_construction(Geo::Line(l)));
    sk.set_construction(Geo::Circle(c), true);
    assert!(sk.is_construction(Geo::Circle(c)));
    assert!(!sk.is_construction(Geo::Line(l)));
    sk.set_construction(Geo::Circle(c), false);
    assert!(!sk.is_construction(Geo::Circle(c)));
    // clearing an entity never flagged leaves nothing behind
    sk.set_construction(Geo::Arc(ArcId(5)), false);
    assert!(!sk.is_construction(Geo::Arc(ArcId(5))));
}

#[test]
fn splines_and_ellipses_keep_their_points_and_flags() {
    let mut sk = Sketch::new();
    let pts: Vec<Pt> = (0..4)
        .map(|i| sk.add_point(i as f64, (i * i) as f64))
        .collect();
    let s = sk.add_spline(pts.clone());
    assert_eq!(sk.spline_points(s), &pts[..]);
    let (c, m) = (sk.add_point(0.0, 0.0), sk.add_point(5.0, 0.0));
    let e = sk.add_ellipse(c, m, 2.0);
    assert_eq!(sk.ellipse(e), (c, m, 2.0));
    sk.set_construction(Geo::Spline(s), true);
    assert!(sk.is_construction(Geo::Spline(s)));
    assert!(!sk.is_construction(Geo::Ellipse(e)));
    // the points stay ordinary points: a constraint moves them
    sk.add_constraint(Constraint::Fixed(pts[0], [1.0, 1.0]));
    assert!(sk.solve().is_solved());
    let q = sk.point(pts[0]);
    assert!(close(q[0], 1.0) && close(q[1], 1.0), "{q:?}");
}

#[test]
fn dimensions_keep_their_expressions_when_others_go() {
    let mut sk = Sketch::new();
    let (a, b, c) = (
        sk.add_point(0.0, 0.0),
        sk.add_point(1.0, 0.0),
        sk.add_point(0.0, 1.0),
    );
    let d0 = sk.add_constraint(Constraint::Distance(a, b, 1.0));
    let d1 = sk.add_constraint(Constraint::Distance(a, c, 1.0));
    sk.set_expr(d1, Some("w / 2".into()));
    assert!(sk.set_value(d1, 3.0));
    assert!(matches!(sk.constraints()[d1], Constraint::Distance(_, _, v) if v == 3.0));
    // removing the first keeps the second's expression with it
    sk.remove_constraint(d0);
    assert_eq!(sk.expr(0), Some("w / 2"));
    assert_eq!(sk.expr(1), None);
    let h = sk.add_constraint(Constraint::Horizontal(a, b));
    assert!(!sk.set_value(h, 2.0));
}

#[test]
fn collinear_lines_share_one_line() {
    let mut s = Sketch::new();
    let (a, b) = (s.add_point(0.0, 0.0), s.add_point(4.0, 1.0));
    let (c, d) = (s.add_point(6.0, 3.0), s.add_point(9.0, 1.5));
    let l1 = s.add_line(a, b);
    let l2 = s.add_line(c, d);
    s.add_constraint(Constraint::Fixed(a, [0.0, 0.0]));
    s.add_constraint(Constraint::Fixed(b, [4.0, 1.0]));
    s.add_constraint(Constraint::Collinear(l1, l2));
    assert_eq!(s.solve(), Status::Solved);
    for q in [c, d] {
        let p = s.point(q);
        assert!(close(p[1], p[0] / 4.0), "{p:?}");
    }
    // each end of the second line keeps one degree of freedom: along the line
    assert_eq!(s.dof().0, 2);
}

#[test]
fn circles_touch_from_outside_or_inside() {
    for (inner, gap) in [(false, 5.0), (true, 1.0)] {
        let mut s = Sketch::new();
        let (o1, o2) = (s.add_point(0.0, 0.0), s.add_point(3.5, 0.7));
        let (c1, c2) = (s.add_circle(o1, 3.0), s.add_circle(o2, 2.0));
        s.add_constraint(Constraint::Fixed(o1, [0.0, 0.0]));
        s.add_constraint(Constraint::Radius(c1, 3.0));
        s.add_constraint(Constraint::Radius(c2, 2.0));
        s.add_constraint(Constraint::Horizontal(o1, o2));
        s.add_constraint(Constraint::TangentCircles(c1, c2, inner));
        assert_eq!(s.solve(), Status::Solved, "inner {inner}");
        assert!(close(s.point(o2)[0], gap), "{:?}", s.point(o2));
        assert_eq!(s.dof().0, 0);
    }
}

#[test]
fn a_point_keeps_its_distance_and_side_of_a_line() {
    let mut s = Sketch::new();
    let (a, b) = (s.add_point(0.0, 0.0), s.add_point(10.0, 0.0));
    let l = s.add_line(a, b);
    let p = s.add_point(3.0, -1.0);
    s.add_constraint(Constraint::Fixed(a, [0.0, 0.0]));
    s.add_constraint(Constraint::Fixed(b, [10.0, 0.0]));
    let i = s.add_constraint(Constraint::PointLineDistance(p, l, -2.5));
    assert_eq!(s.solve(), Status::Solved);
    assert!(close(s.point(p)[1], -2.5), "{:?}", s.point(p));
    // a new value keeps the side (below the line)
    assert!(s.set_value(i, 4.0));
    assert_eq!(s.solve(), Status::Solved);
    assert!(close(s.point(p)[1], -4.0), "{:?}", s.point(p));
}

#[test]
fn an_arc_of_given_radius_and_length_spans_its_angle() {
    let mut s = Sketch::new();
    let (c, st, en) = (
        s.add_point(0.0, 0.0),
        s.add_point(5.0, 0.0),
        s.add_point(0.0, 5.0),
    );
    let a = s.add_arc(c, st, en);
    s.add_constraint(Constraint::Fixed(c, [0.0, 0.0]));
    s.add_constraint(Constraint::Fixed(st, [5.0, 0.0]));
    // a third of a turn on radius 5
    let want = 5.0 * 2.0 * PI / 3.0;
    s.add_constraint(Constraint::ArcLength(a, want));
    assert_eq!(s.solve(), Status::Solved);
    let e = s.point(en);
    assert!(close(e[1].atan2(e[0]), 2.0 * PI / 3.0), "{e:?}");
    assert!(close(e[0].hypot(e[1]), 5.0));
    assert_eq!(s.dof().0, 0);
}

#[test]
fn a_triangle_turned_a_quarter_in_one_drag_keeps_its_orientation() {
    use crate::Constraint as K;
    // A fixed, B 100 from it, C 58.3 from A and 58.3 from B to the left of A→B
    let mut s = Sketch::new();
    let a = s.add_point(0.0, 0.0);
    let b = s.add_point(100.0, 0.0);
    let c = s.add_point(50.0, 30.0);
    s.add_constraint(K::Fixed(a, [0.0, 0.0]));
    s.add_constraint(K::Distance(a, b, 100.0));
    let d = 50.0f64.hypot(30.0);
    s.add_constraint(K::Distance(a, c, d));
    s.add_constraint(K::Distance(b, c, d));
    // the start puts C where the triangle turned with B leaves it, not on the nearer mirror
    // image (30, 50), and holds it
    let mut turned = s.clone();
    turned.constraints.push(K::Fixed(b, [0.0, 100.0]));
    let seed = crate::construct::seed(&turned);
    assert!(
        (seed.x[4] + 30.0).abs() < 1e-9 && (seed.x[5] - 50.0).abs() < 1e-9,
        "{:?}",
        seed.x
    );
    assert!(seed.held.iter().all(|h| *h));
    assert!(s.drag(b, [0.0, 100.0]).is_solved());
    let pc = s.point(c);
    assert!(
        (pc[0] + 30.0).abs() < 1e-6 && (pc[1] - 50.0).abs() < 1e-6,
        "{pc:?}"
    );
}

#[test]
fn a_long_strip_of_triangles_is_placed_without_iterating() {
    use crate::Constraint as K;
    let n = 200;
    let mut s = Sketch::new();
    let ids: Vec<Pt> = (0..n)
        .map(|k| {
            s.add_point(
                10.0 * (k / 2) as f64 + 5.0 * (k % 2) as f64,
                8.0 * (k % 2) as f64,
            )
        })
        .collect();
    s.add_constraint(K::Fixed(ids[0], [0.0, 0.0]));
    s.add_constraint(K::Horizontal(ids[0], ids[2]));
    let dist = |s: &Sketch, a: Pt, b: Pt| {
        let (p, q) = (s.point(a), s.point(b));
        (p[0] - q[0]).hypot(p[1] - q[1])
    };
    for k in 1..n {
        let v = dist(&s, ids[k - 1], ids[k]);
        s.add_constraint(K::Distance(ids[k - 1], ids[k], v));
        if k >= 2 {
            let v = dist(&s, ids[k - 2], ids[k]);
            s.add_constraint(K::Distance(ids[k - 2], ids[k], v));
        }
    }
    let side = |s: &Sketch| -> Vec<bool> {
        (2..n)
            .map(|k| {
                let (a, b, c) = (s.point(ids[k - 2]), s.point(ids[k - 1]), s.point(ids[k]));
                (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) > 0.0
            })
            .collect()
    };
    let before = side(&s);
    // the first triangle's side 20% longer: everything after it moves
    s.set_value(3, 1.2 * dist(&s, ids[1], ids[2]));
    let seed = crate::construct::seed(&s);
    assert!(seed.held.iter().all(|h| *h), "every unknown placed");
    assert!(s.solve().is_solved());
    assert_eq!(side(&s), before);
    assert!(s.residuals(&s.x).iter().all(|r| r.abs() < 1e-9));
}

#[test]
fn rectangles_dimensioned_from_a_fixed_corner_are_built_and_angles_pick_their_ray() {
    use crate::Constraint as K;
    let mut s = Sketch::new();
    let p: Vec<Pt> = [(0.0, 0.0), (80.0, 1.0), (79.0, 52.0), (-2.0, 50.0)]
        .iter()
        .map(|&(x, y)| s.add_point(x, y))
        .collect();
    let l: Vec<crate::Line> = (0..4).map(|i| s.add_line(p[i], p[(i + 1) % 4])).collect();
    s.add_constraint(K::Fixed(p[0], [0.0, 0.0]));
    s.add_constraint(K::Horizontal(p[0], p[1]));
    s.add_constraint(K::Vertical(p[1], p[2]));
    s.add_constraint(K::Horizontal(p[2], p[3]));
    s.add_constraint(K::Vertical(p[3], p[0]));
    s.add_constraint(K::HorizontalDistance(p[0], p[1], 120.0));
    s.add_constraint(K::VerticalDistance(p[1], p[2], 30.0));
    let seed = crate::construct::seed(&s);
    assert!(seed.held.iter().all(|h| *h));
    assert!(s.solve().is_solved());
    assert_eq!(s.point(p[2]), [120.0, 30.0]);
    // a line at 30 degrees to the bottom from its far corner, 40 long: one way only
    let q = s.add_point(150.0, 10.0);
    let slant = s.add_line(p[1], q);
    s.add_constraint(K::Angle(l[0], slant, 30f64.to_radians()));
    s.add_constraint(K::Distance(p[1], q, 40.0));
    let seed = crate::construct::seed(&s);
    assert!(seed.held.iter().all(|h| *h));
    assert!(s.solve().is_solved());
    let pq = s.point(q);
    let want = [
        120.0 + 40.0 * 30f64.to_radians().cos(),
        40.0 * 30f64.to_radians().sin(),
    ];
    assert!(
        (pq[0] - want[0]).abs() < 1e-9 && (pq[1] - want[1]).abs() < 1e-9,
        "{pq:?}"
    );
}

#[test]
fn a_triangle_hung_by_three_bars_is_placed_by_merging_clusters() {
    // A and B fixed; C, D, E a rigid triangle hung from A (by C and E) and B (by D): no point
    // has two placed neighbours, so propagation alone places none of them
    let mut s = Sketch::new();
    let a = s.add_point(0.0, 0.0);
    let b = s.add_point(10.0, 0.0);
    let c = s.add_point(1.0, 4.0);
    let d = s.add_point(8.0, 5.0);
    let e = s.add_point(4.0, 8.0);
    s.add_constraint(Constraint::Fixed(a, [0.0, 0.0]));
    s.add_constraint(Constraint::Fixed(b, [10.0, 0.0]));
    for (p, q, l) in [
        (a, c, 4.0),
        (c, d, 7.0),
        (d, b, 5.5),
        (c, e, 5.0),
        (d, e, 4.5),
        (a, e, 8.5),
    ] {
        s.add_constraint(Constraint::Distance(p, q, l));
    }
    let seed = crate::construct::seed(&s);
    assert!(seed.held.iter().all(|h| *h), "every point placed");
    let at = |p: Pt| {
        let [ix, iy] = s.points[p.0];
        [seed.x[ix], seed.x[iy]]
    };
    let dist = |p: Pt, q: Pt| {
        let (u, v) = (at(p), at(q));
        (u[0] - v[0]).hypot(u[1] - v[1])
    };
    for (p, q, l) in [
        (a, c, 4.0),
        (c, d, 7.0),
        (d, b, 5.5),
        (c, e, 5.0),
        (d, e, 4.5),
        (a, e, 8.5),
    ] {
        assert!(
            (dist(p, q) - l).abs() < 1e-9,
            "{p:?}-{q:?}: {} vs {l}",
            dist(p, q)
        );
    }
    // on the branch the sketch was on: above A–B, the triangle C, D, E turning as it did
    let turn = |p: [f64; 2], q: [f64; 2], r: [f64; 2]| {
        (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    };
    assert!(at(c)[1] > 0.0 && at(d)[1] > 0.0 && at(e)[1] > 0.0);
    assert!(turn(at(c), at(d), at(e)) > 0.0);
    assert_eq!(s.solve(), Status::Solved);
}

#[test]
fn a_hung_triangle_keeps_its_branch_through_large_edits() {
    // the bars re-dimensioned far from where they were: each solve starts from the merged
    // clusters, on the side the points were, and never falls into a mirror image
    let mut s = Sketch::new();
    let a = s.add_point(0.0, 0.0);
    let b = s.add_point(10.0, 0.0);
    let c = s.add_point(1.0, 4.0);
    let d = s.add_point(8.0, 5.0);
    let e = s.add_point(4.0, 8.0);
    s.add_constraint(Constraint::Fixed(a, [0.0, 0.0]));
    s.add_constraint(Constraint::Fixed(b, [10.0, 0.0]));
    let mut ids = Vec::new();
    for (p, q, l) in [
        (a, c, 4.0),
        (c, d, 7.0),
        (d, b, 5.5),
        (c, e, 5.0),
        (d, e, 4.5),
        (a, e, 8.5),
    ] {
        ids.push(s.add_constraint(Constraint::Distance(p, q, l)));
    }
    assert_eq!(s.solve(), Status::Solved);
    let turn = |s: &Sketch| {
        let (p, q, r) = (s.point(c), s.point(d), s.point(e));
        (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    };
    // targets made from shapes whose triangles A–C–E, C–D–E and A–D–B turn as at the start
    // (so each is reachable on the sketch's branch), far apart, all six bars set at once
    let targets = [
        ([-2.9, 6.8], [7.1, 2.3], [10.0, 7.7]),
        ([1.7, 6.1], [10.4, 1.0], [7.6, 8.9]),
        ([-0.3, 0.7], [11.9, 4.0], [7.2, 11.8]),
        ([2.3, 7.3], [10.5, 7.5], [8.6, 12.9]),
    ];
    let len = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).hypot(p[1] - q[1]);
    for (tc, td, te) in targets {
        let (ta, tb) = ([0.0, 0.0], [10.0, 0.0]);
        let bars = [
            len(ta, tc),
            len(tc, td),
            len(td, tb),
            len(tc, te),
            len(td, te),
            len(ta, te),
        ];
        for (k, v) in bars.iter().enumerate() {
            assert!(s.set_value(ids[k], *v));
        }
        assert_eq!(s.solve(), Status::Solved, "{tc:?} {td:?} {te:?}");
        assert!(
            turn(&s) > 0.0,
            "{tc:?} {td:?} {te:?}: the triangle turned over"
        );
        for (p, t) in [(c, tc), (d, td), (e, te)] {
            assert!(
                len(s.point(p), t) < 1e-6,
                "{p:?} at {:?}, not {t:?}",
                s.point(p)
            );
        }
    }
}

#[test]
fn a_hung_triangle_drawn_as_separate_lines_is_placed_too() {
    // the same structure as six lines, each with its own end points made coincident (as the
    // sketcher draws them): coincident points count as one
    let mut s = Sketch::new();
    let at = [[0.0, 0.0], [10.0, 0.0], [1.0, 4.0], [8.0, 5.0], [4.0, 8.0]];
    let fixed = [s.add_point(0.0, 0.0), s.add_point(10.0, 0.0)];
    s.add_constraint(Constraint::Fixed(fixed[0], [0.0, 0.0]));
    s.add_constraint(Constraint::Fixed(fixed[1], [10.0, 0.0]));
    let mut ends: Vec<Vec<Pt>> = vec![vec![fixed[0]], vec![fixed[1]], vec![], vec![], vec![]];
    for (i, j, l) in [
        (0, 2, 4.0),
        (2, 3, 7.0),
        (3, 1, 5.5),
        (2, 4, 5.0),
        (3, 4, 4.5),
        (0, 4, 8.5),
    ] {
        let p = s.add_point(at[i][0] + 0.3, at[i][1] - 0.2);
        let q = s.add_point(at[j][0] - 0.2, at[j][1] + 0.3);
        s.add_constraint(Constraint::Distance(p, q, l));
        ends[i].push(p);
        ends[j].push(q);
    }
    for e in &ends {
        for w in e.windows(2) {
            s.add_constraint(Constraint::Coincident(w[0], w[1]));
        }
    }
    let seed = crate::construct::seed(&s);
    assert!(seed.held.iter().all(|h| *h), "every point placed");
    assert_eq!(s.solve(), Status::Solved);
}

#[test]
fn a_conflict_is_named() {
    // two fixed points 1 apart and a distance of 3 between them: the distance is set aside
    // (one equation against the fixings' two each) and does not hold once the rest solves
    let mut s = Sketch::new();
    let (a, b) = (s.add_point(0.0, 0.0), s.add_point(1.0, 0.0));
    s.add_constraint(Constraint::Fixed(a, [0.0, 0.0]));
    s.add_constraint(Constraint::Fixed(b, [1.0, 0.0]));
    s.add_constraint(Constraint::Distance(a, b, 3.0));
    assert!(!s.solve().is_solved());
    let d = s.diagnose();
    assert_eq!(d.conflicting, vec![2], "{d:?}");
    assert!(d.redundant.is_empty(), "{d:?}");
    assert!(
        d.groups.iter().any(|g| g.contains(&2) && g.len() >= 2),
        "{d:?}"
    );
    assert!(
        d.unsatisfied.contains(&2) || !d.unsatisfied.is_empty(),
        "{d:?}"
    );
}

#[test]
fn a_redundant_constraint_is_named_and_the_newer_one_goes() {
    let mut s = Sketch::new();
    let (a, b) = (s.add_point(0.0, 0.0), s.add_point(1.0, 0.1));
    s.add_constraint(Constraint::Fixed(a, [0.0, 0.0]));
    s.add_constraint(Constraint::Horizontal(a, b));
    s.add_constraint(Constraint::Distance(a, b, 2.0));
    s.add_constraint(Constraint::Horizontal(a, b));
    assert!(s.solve().is_solved());
    let d = s.diagnose();
    assert_eq!(d.redundant, vec![3], "{d:?}");
    assert!(d.conflicting.is_empty(), "{d:?}");
    assert_eq!(d.dof, 0);
    assert_eq!(s.dof(), (0, 1));
    assert!(d.free_points.is_empty(), "{d:?}");
}

#[test]
fn a_triangle_that_cannot_close_names_one_of_its_sides() {
    // sides 1, 1 and 5: no triangle; the solver ends with the points in a row, where the
    // three distances depend on one another
    let mut s = Sketch::new();
    let (a, b, c) = (
        s.add_point(0.0, 0.0),
        s.add_point(1.0, 0.0),
        s.add_point(1.5, 0.5),
    );
    s.add_constraint(Constraint::Fixed(a, [0.0, 0.0]));
    s.add_constraint(Constraint::Horizontal(a, b));
    s.add_constraint(Constraint::Distance(a, b, 1.0));
    s.add_constraint(Constraint::Distance(b, c, 1.0));
    s.add_constraint(Constraint::Distance(a, c, 5.0));
    assert!(!s.solve().is_solved());
    let d = s.diagnose();
    assert!(!d.conflicting.is_empty(), "{d:?}");
    assert!(d.conflicting.iter().all(|c| [2, 3, 4].contains(c)), "{d:?}");
    // without them the rest solves
    let mut rest = s.clone();
    for &c in d.conflicting.iter().rev() {
        rest.remove_constraint(c);
    }
    assert!(rest.solve().is_solved());
}

#[test]
fn independent_redundancies_are_each_named() {
    // a rectangle held by horizontals and verticals, with a parallel and a perpendicular on
    // top that the four already imply: two separate redundancies
    let mut s = Sketch::new();
    let p = [
        s.add_point(0.0, 0.0),
        s.add_point(4.0, 0.1),
        s.add_point(4.1, 3.0),
        s.add_point(-0.1, 2.9),
    ];
    let l: Vec<Line> = (0..4).map(|i| s.add_line(p[i], p[(i + 1) % 4])).collect();
    s.add_constraint(Constraint::Fixed(p[0], [0.0, 0.0]));
    s.add_constraint(Constraint::Horizontal(p[0], p[1]));
    s.add_constraint(Constraint::Vertical(p[1], p[2]));
    s.add_constraint(Constraint::Horizontal(p[2], p[3]));
    s.add_constraint(Constraint::Vertical(p[3], p[0]));
    s.add_constraint(Constraint::Distance(p[0], p[1], 4.0));
    s.add_constraint(Constraint::Distance(p[1], p[2], 3.0));
    s.add_constraint(Constraint::Parallel(l[0], l[2]));
    s.add_constraint(Constraint::Perpendicular(l[1], l[2]));
    assert!(s.solve().is_solved());
    let d = s.diagnose();
    assert_eq!(d.redundant.len(), 2, "{d:?}");
    assert!(d.conflicting.is_empty(), "{d:?}");
    // removing them leaves the same sketch fully held
    let mut rest = s.clone();
    for &c in d.redundant.iter().rev() {
        rest.remove_constraint(c);
    }
    assert!(rest.solve().is_solved());
    assert_eq!(rest.dof(), (0, 0));
}

#[test]
fn an_arcs_own_equation_is_never_set_aside() {
    // an arc's radius given twice: by its radius and by the distance to its start; the
    // arc's own equation (both ends equally far) stays, one of the two given goes
    let mut s = Sketch::new();
    let (c, a, b) = (
        s.add_point(0.0, 0.0),
        s.add_point(2.0, 0.0),
        s.add_point(0.0, 2.0),
    );
    let arc = s.add_arc(c, a, b);
    s.add_constraint(Constraint::Fixed(c, [0.0, 0.0]));
    s.add_constraint(Constraint::ArcRadius(arc, 2.0));
    s.add_constraint(Constraint::Distance(c, b, 2.0));
    assert!(s.solve().is_solved());
    let d = s.diagnose();
    assert_eq!(d.redundant.len(), 1, "{d:?}");
    assert!([1, 2].contains(&d.redundant[0]), "{d:?}");
}

#[test]
fn free_points_and_radii_are_the_ones_left_loose() {
    let mut s = Sketch::new();
    let (a, b) = (s.add_point(0.0, 0.0), s.add_point(3.0, 1.0));
    s.add_line(a, b);
    let o = s.add_point(5.0, 5.0);
    let circle = s.add_circle(o, 1.0);
    s.add_constraint(Constraint::Fixed(a, [0.0, 0.0]));
    s.add_constraint(Constraint::Fixed(o, [5.0, 5.0]));
    assert!(s.solve().is_solved());
    let d = s.diagnose();
    assert_eq!(d.free_points, vec![b], "{d:?}");
    assert_eq!(d.free_radii, vec![circle], "{d:?}");
    // the distance alone leaves b free to swing round a
    s.add_constraint(Constraint::Distance(a, b, 5.0));
    assert!(s.solve().is_solved());
    assert_eq!(s.diagnose().free_points, vec![b]);
    s.add_constraint(Constraint::Horizontal(a, b));
    s.add_constraint(Constraint::Radius(circle, 2.0));
    assert!(s.solve().is_solved());
    let d = s.diagnose();
    assert!(d.free_points.is_empty() && d.free_radii.is_empty(), "{d:?}");
    assert_eq!(d.dof, 0);
}

#[test]
fn an_ellipse_is_free_until_its_minor_axis_is_held_too() {
    let mut s = Sketch::new();
    let (c, m) = (s.add_point(0.0, 0.0), s.add_point(3.0, 0.0));
    let e = s.add_ellipse(c, m, 1.0);
    s.add_constraint(Constraint::Fixed(c, [0.0, 0.0]));
    s.add_constraint(Constraint::Fixed(m, [3.0, 0.0]));
    assert!(s.solve().is_solved());
    let d = s.diagnose();
    // its points are held, its minor semi-axis is not
    assert!(d.free_points.is_empty(), "{d:?}");
    assert_eq!(d.free_ellipses, vec![e], "{d:?}");
    assert_eq!(d.dof, 1);
}

#[test]
#[ignore]
fn diagnose_timing() {
    for n in [50usize, 150, 300] {
        let mut s = Sketch::new();
        let pts: Vec<Pt> = (0..n)
            .map(|i| {
                let t = std::f64::consts::TAU * i as f64 / n as f64;
                s.add_point(10.0 * t.cos(), 10.0 * t.sin())
            })
            .collect();
        let lines: Vec<Line> = (0..n)
            .map(|i| s.add_line(pts[i], pts[(i + 1) % n]))
            .collect();
        s.add_constraint(Constraint::Fixed(pts[0], s.point(pts[0])));
        for i in 1..n {
            s.add_constraint(Constraint::EqualLength(lines[0], lines[i]));
        }
        s.add_constraint(Constraint::Parallel(lines[0], lines[n / 2]));
        // twenty lengths given twice over
        for i in 1..=20 {
            s.add_constraint(Constraint::EqualLength(lines[i], lines[0]));
        }
        let t = std::time::Instant::now();
        let _ = s.solve();
        let ts = t.elapsed();
        let t = std::time::Instant::now();
        let d = s.diagnose();
        eprintln!(
            "n {n}: vars {}, solve {:?}, diagnose {:?}, dof {}, redundant {}",
            2 * n,
            ts,
            t.elapsed(),
            d.dof,
            d.redundant.len()
        );
        assert_eq!(d.redundant.len(), 20);
    }
}

/// A 4 × 3 rectangle held by horizontals, verticals and two dimensions.
fn held_rectangle() -> (Sketch, [Pt; 4]) {
    let mut s = Sketch::new();
    let p = [
        s.add_point(0.0, 0.0),
        s.add_point(4.2, 0.1),
        s.add_point(3.9, 2.8),
        s.add_point(0.1, 3.1),
    ];
    for i in 0..4 {
        s.add_line(p[i], p[(i + 1) % 4]);
    }
    s.add_constraint(Constraint::Fixed(p[0], [0.0, 0.0]));
    s.add_constraint(Constraint::Horizontal(p[0], p[1]));
    s.add_constraint(Constraint::Vertical(p[1], p[2]));
    s.add_constraint(Constraint::Horizontal(p[2], p[3]));
    s.add_constraint(Constraint::Vertical(p[3], p[0]));
    s.add_constraint(Constraint::HorizontalDistance(p[0], p[1], 4.0));
    s.add_constraint(Constraint::VerticalDistance(p[1], p[2], 3.0));
    assert!(s.solve().is_solved());
    (s, p)
}

#[test]
fn a_reference_dimension_measures_and_drives_nothing() {
    let (mut s, p) = held_rectangle();
    // the diagonal, as a reference: measured 5, nothing held twice
    let i = s.add_constraint(Constraint::Distance(p[0], p[2], 1.0));
    assert!(s.set_reference(i, true));
    assert!(s.is_reference(i));
    assert!(s.solve().is_solved());
    assert!(matches!(s.constraints()[i], Constraint::Distance(_, _, d) if (d - 5.0).abs() < 1e-9));
    let d = s.diagnose();
    assert!(d.redundant.is_empty() && d.conflicting.is_empty(), "{d:?}");
    assert_eq!(s.dof(), (0, 0));
    // the width changed: the reference follows
    assert!(s.set_value(5, 8.0));
    assert!(s.solve().is_solved());
    let want = 8f64.hypot(3.0);
    assert!(matches!(s.constraints()[i], Constraint::Distance(_, _, d) if (d - want).abs() < 1e-9));
    // a reference's own value is not set by hand
    assert!(!s.set_value(i, 2.0));
    // made driving again it holds what it measured: solvable, and now redundant
    assert!(s.set_reference(i, false));
    assert!(s.solve().is_solved());
    assert_eq!(s.diagnose().redundant, vec![i]);
    // only dimensions can be references
    assert!(!s.set_reference(1, true));
}

#[test]
fn findings_name_constraints_as_listed_with_references_among_them() {
    let (mut s, p) = held_rectangle();
    // a reference first, then a driving width that conflicts with the one given
    let r = s.add_constraint(Constraint::Distance(p[1], p[3], 0.0));
    s.set_reference(r, true);
    let bad = s.add_constraint(Constraint::Distance(p[2], p[3], 7.0));
    assert!(!s.solve().is_solved());
    let d = s.diagnose();
    assert_eq!(d.conflicting, vec![bad], "{d:?}");
    assert!(d.groups.iter().all(|g| !g.contains(&r)), "{d:?}");
    // removing a constraint keeps the reference flags with their constraints
    s.remove_constraint(0);
    assert!(s.is_reference(r - 1) && !s.is_reference(bad - 1));
}

#[test]
fn a_drawing_without_sizes_is_scaled_by_its_first_one() {
    let mut s = Sketch::new();
    let p: Vec<Pt> = [[-1.0, -1.0], [3.0, -1.0], [3.0, 1.0]]
        .iter()
        .map(|&[x, y]| s.add_point(x, y))
        .collect();
    let c = s.add_circle(p[2], 0.5);
    s.add_constraint(Constraint::Horizontal(p[0], p[1]));
    let i = s.add_constraint(Constraint::Distance(p[0], p[1], 4.0));
    assert!(s.scale_with(i, 20.0));
    assert!(s.solve().is_solved());
    let near = |a: f64, b: f64| (a - b).abs() < 1e-9;
    assert!(near(s.point(p[1])[0], 60.0) && near(s.point(p[2])[1], 20.0));
    assert!(near(s.radius(c), 10.0));
    // a second length given, or a point held away from the origin: nothing is scaled
    let r = s.add_constraint(Constraint::Radius(c, 10.0));
    assert!(!s.scale_with(i, 2.0));
    s.remove_constraint(r);
    s.add_constraint(Constraint::Fixed(p[0], [-20.0, -20.0]));
    assert!(!s.scale_with(i, 2.0));
    assert!(near(s.point(p[1])[0], 60.0));
}
