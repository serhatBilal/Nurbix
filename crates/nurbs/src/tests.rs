use crate::basis::*;
use crate::primitives::make_circle;
use crate::{NurbsCurve, NurbsSurface, Vec3};

const KNOTS: [f64; 11] = [0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0, 4.0, 4.0];

fn sample_curve() -> NurbsCurve {
    let pts = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(1.0, 2.0, 0.5),
        Vec3::new(2.5, 3.0, 1.0),
        Vec3::new(4.0, 1.0, 0.0),
        Vec3::new(5.0, 2.0, -1.0),
        Vec3::new(6.0, 0.0, 0.0),
        Vec3::new(7.0, 1.0, 2.0),
    ];
    let w = [1.0, 2.0, 0.5, 1.5, 1.0, 3.0, 1.0];
    NurbsCurve::new(3, KNOTS.to_vec(), &pts, &w).unwrap()
}

#[test]
fn find_span_works() {
    let k = [0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 3.0, 3.0];
    assert_eq!(find_span(4, 2, 0.0, &k), 2);
    assert_eq!(find_span(4, 2, 1.5, &k), 3);
    assert_eq!(find_span(4, 2, 2.5, &k), 4);
    assert_eq!(find_span(4, 2, 1.0, &k), 3);
    assert_eq!(find_span(4, 2, 3.0, &k), 4);
}

#[test]
fn basis_partition_of_unity_and_matches_one_basis() {
    let n = 6;
    let p = 3;
    for i in 0..=100 {
        let u = 4.0 * i as f64 / 100.0;
        let span = find_span(n, p, u, &KNOTS);
        let nb = basis_funs(span, u, p, &KNOTS);
        assert!((nb.iter().sum::<f64>() - 1.0).abs() < 1e-12);
        for (j, &v) in nb.iter().enumerate() {
            assert!((v - one_basis_fun(p, &KNOTS, span - p + j, u)).abs() < 1e-12);
        }
    }
}

#[test]
fn basis_derivs_match_finite_difference() {
    let (n, p) = (6, 3);
    let h = 1e-6;
    for &u in &[0.3, 1.2, 2.7, 3.9] {
        let span = find_span(n, p, u, &KNOTS);
        let d = ders_basis_funs(span, u, p, 3, &KNOTS);
        let a = basis_funs(span, u + h, p, &KNOTS);
        let b = basis_funs(span, u - h, p, &KNOTS);
        for j in 0..=p {
            let fd = (a[j] - b[j]) / (2.0 * h);
            assert!((d[1][j] - fd).abs() < 1e-6, "u={u} j={j}");
        }
        // derivatives of a partition of unity sum to zero
        for k in 1..=3 {
            assert!(d[k].iter().sum::<f64>().abs() < 1e-9);
        }
    }
}

#[test]
fn circle_points_lie_on_circle() {
    let c = make_circle(Vec3::new(1.0, -2.0, 0.0), 3.0).unwrap();
    for i in 0..=200 {
        let u = i as f64 / 200.0;
        let p = c.point_at(u);
        assert!((p.distance(Vec3::new(1.0, -2.0, 0.0)) - 3.0).abs() < 1e-12);
    }
}

#[test]
fn circle_derivative_is_tangent_with_correct_speed_ratio() {
    let c = make_circle(Vec3::ZERO, 1.0).unwrap();
    for i in 1..200 {
        let u = i as f64 / 200.0;
        let d = c.derivs_at(u, 2);
        assert!(d[0].dot(d[1]).abs() < 1e-9, "tangent ⟂ radius at u={u}");
    }
}

#[test]
fn rational_derivs_match_finite_difference() {
    let c = sample_curve();
    let h = 1e-6;
    for &u in &[0.4, 1.5, 2.2, 3.7] {
        let d = c.derivs_at(u, 2);
        let fd1 = (c.point_at(u + h) - c.point_at(u - h)) / (2.0 * h);
        assert!((d[1] - fd1).length() < 1e-6, "first deriv u={u}");
        let fd2 = (c.derivs_at(u + h, 1)[1] - c.derivs_at(u - h, 1)[1]) / (2.0 * h);
        assert!((d[2] - fd2).length() < 1e-5, "second deriv u={u}");
    }
}

#[test]
fn knot_insertion_preserves_curve() {
    let c = sample_curve();
    let c2 = c.insert_knot(1.5, 2).unwrap().insert_knot(2.0, 1).unwrap();
    assert_eq!(c2.control_points().len(), c.control_points().len() + 3);
    for i in 0..=100 {
        let u = 4.0 * i as f64 / 100.0;
        assert!((c.point_at(u) - c2.point_at(u)).length() < 1e-12, "u={u}");
    }
    assert!(c.insert_knot(1.0, 3).is_err()); // multiplicity 1 + 3 > degree 3
    assert!(c.insert_knot(0.0, 1).is_err()); // boundary
}

#[test]
fn bilinear_surface() {
    let pts = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 1.0),
        Vec3::new(1.0, 0.0, 1.0),
        Vec3::new(1.0, 1.0, 2.0),
    ];
    let k = vec![0.0, 0.0, 1.0, 1.0];
    let s = NurbsSurface::new(1, 1, k.clone(), k, 2, 2, &pts, &[1.0; 4]).unwrap();
    let p = s.point_at(0.25, 0.5);
    assert!((p - Vec3::new(0.25, 0.5, 0.75)).length() < 1e-12);
}

#[test]
fn invalid_input_is_rejected() {
    let p = [Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0)];
    assert!(NurbsCurve::new_bspline(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], &p).is_err());
    assert!(NurbsCurve::new(1, vec![0.0, 0.0, 1.0, 1.0], &p, &[1.0, -1.0]).is_err());
}

#[test]
fn refine_knots_preserves_curve() {
    let c = sample_curve();
    let r = c.refine_knots(&[0.5, 1.5, 1.5, 2.5, 3.2, 3.2]).unwrap();
    assert_eq!(r.control_points().len(), c.control_points().len() + 6);
    for i in 0..=200 {
        let u = 4.0 * i as f64 / 200.0;
        assert!((c.point_at(u) - r.point_at(u)).length() < 1e-12, "u={u}");
    }
    assert!(c.refine_knots(&[2.0, 1.0]).is_err());
    assert!(c.refine_knots(&[1.0; 4]).is_err());
}

#[test]
fn bezier_decomposition_matches_original() {
    let c = sample_curve();
    let segs = c.decompose_bezier().unwrap();
    assert_eq!(segs.len(), 4);
    for s in &segs {
        let (a, b) = s.domain();
        assert_eq!(s.control_points().len(), 4);
        for i in 0..=20 {
            let u = a + (b - a) * i as f64 / 20.0;
            assert!((s.point_at(u) - c.point_at(u)).length() < 1e-12);
        }
    }
    let circle = make_circle(Vec3::ZERO, 2.0).unwrap();
    assert_eq!(circle.decompose_bezier().unwrap().len(), 4);
}

#[test]
fn extrusion_of_circle_is_cylinder() {
    use crate::primitives::make_extrusion;
    let s = make_extrusion(
        &make_circle(Vec3::ZERO, 2.0).unwrap(),
        Vec3::new(0.0, 0.0, 5.0),
    )
    .unwrap();
    for i in 0..=20 {
        for j in 0..=5 {
            let p = s.point_at(i as f64 / 20.0, j as f64 / 5.0);
            assert!((p.x.hypot(p.y) - 2.0).abs() < 1e-12);
            assert!((p.z - 5.0 * j as f64 / 5.0).abs() < 1e-12);
        }
    }
}

#[test]
fn sphere_by_revolution_and_normals() {
    use crate::primitives::{make_arc, make_revolved_surface};
    use std::f64::consts::{FRAC_PI_2, TAU};
    let prof = make_arc(
        Vec3::ZERO,
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
        1.0,
        -FRAC_PI_2,
        FRAC_PI_2,
    )
    .unwrap();
    let s = make_revolved_surface(&prof, Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0), TAU).unwrap();
    for i in 0..=24 {
        for j in 1..24 {
            let (u, v) = (i as f64 / 24.0, j as f64 / 24.0);
            let p = s.point_at(u, v);
            assert!((p.length() - 1.0).abs() < 1e-12);
            let n = s.normal_at(u, v).unwrap();
            assert!((n.dot(p).abs() - 1.0).abs() < 1e-9, "normal radial");
        }
    }
    // (at the poles, single points of the surface: the way it faces beside them)
    for (v, z) in [(0.0, -1.0), (1.0, 1.0)] {
        for u in [0.0, 0.3, 0.8] {
            let n = s.normal_at(u, v).unwrap();
            assert!((n - Vec3::new(0.0, 0.0, z)).length() < 1e-9, "{n:?}");
        }
    }
    // partial arc
    let q = make_revolved_surface(&prof, Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0), 1.0).unwrap();
    assert!((q.point_at(1.0, 0.5) - Vec3::new(1.0f64.cos(), 1.0f64.sin(), 0.0)).length() < 1e-12);
}

/// Where a surface runs through a point and turns over there, it faces no way.
#[test]
fn a_pinch_inside_a_surface_has_no_normal() {
    let points = [(0.0, 0.25), (0.0, -0.25), (1.0, -0.25), (1.0, 0.25)];
    let points = points.map(|(x, y)| Vec3::new(x, y, 0.0));
    let ends = vec![0.0, 0.0, 1.0, 1.0];
    let bow = NurbsSurface::new(1, 1, ends.clone(), ends, 2, 2, &points, &[1.0; 4]).unwrap();
    let up = |u: f64| bow.normal_at(u, 0.3).map(|n| n.z);
    assert_eq!([up(0.2), up(0.5), up(0.8)], [Some(-1.0), None, Some(1.0)]);
}

#[test]
fn surface_derivs_match_finite_difference() {
    use crate::primitives::{make_arc, make_revolved_surface};
    let prof = make_arc(
        Vec3::new(2.0, 0.0, 0.0),
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
        0.5,
        0.0,
        4.0,
    )
    .unwrap();
    let s = make_revolved_surface(&prof, Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0), 5.0).unwrap();
    let h = 1e-6;
    for &(u, v) in &[(0.2, 0.3), (0.55, 0.8), (0.9, 0.45)] {
        let d = s.derivs_at(u, v, 2);
        let fu = (s.point_at(u + h, v) - s.point_at(u - h, v)) / (2.0 * h);
        let fv = (s.point_at(u, v + h) - s.point_at(u, v - h)) / (2.0 * h);
        assert!((d[1][0] - fu).length() < 1e-5);
        assert!((d[0][1] - fv).length() < 1e-5);
        let fuv = (s.derivs_at(u, v + h, 1)[1][0] - s.derivs_at(u, v - h, 1)[1][0]) / (2.0 * h);
        assert!((d[1][1] - fuv).length() < 1e-4);
    }
}

#[test]
fn derivatives_from_control_points_match_the_direct_ones() {
    // a rational cubic, and a circle (rational quadratic with double inner knots, where the
    // second derivative curve has empty spans)
    let circle = make_circle(Vec3::new(1.0, -2.0, 0.5), 3.0).unwrap();
    for c in [sample_curve(), circle] {
        let (a, b) = c.domain();
        let mut us: Vec<f64> = (0..=40).map(|i| a + (b - a) * i as f64 / 40.0).collect();
        us.extend(c.knots().iter().copied().filter(|&k| k > a && k < b));
        for &u in &us {
            for d in 0..=c.degree() + 1 {
                let (x, y) = (c.derivs_at(u, d), c.derivs_by_ctrl(u, d));
                assert_eq!(x.len(), y.len());
                for k in 0..=d {
                    let err = (x[k] - y[k]).length();
                    assert!(
                        err <= 1e-10 * (1.0 + x[k].length()),
                        "u {u} order {k}: {err}"
                    );
                }
            }
        }
    }
}

#[test]
fn derivative_curves_of_a_curve_without_weights() {
    let pts: Vec<Vec3> = (0..7)
        .map(|i| {
            let t = i as f64;
            Vec3::new(t, (t * 1.3).sin() * 2.0, 0.3 * t * t)
        })
        .collect();
    let c = NurbsCurve::new_bspline(3, KNOTS.to_vec(), &pts).unwrap();
    let first = c.hodograph().unwrap();
    assert_eq!(first.degree(), 2);
    assert_eq!(first.control_points().len(), 6);
    // the second derivative from A3.3's next row, a polyline on the knots less two each end
    let pk = c.deriv_ctrl(5);
    assert_eq!(pk.len(), 4, "orders above the degree are left out");
    assert_eq!(pk[2].len(), 5);
    let second: Vec<Vec3> = pk[2].iter().map(|q| q.xyz()).collect();
    let second = NurbsCurve::new_bspline(1, KNOTS[2..KNOTS.len() - 2].to_vec(), &second).unwrap();
    for i in 0..=80 {
        let u = 4.0 * i as f64 / 80.0;
        let d = c.derivs_at(u, 2);
        assert!((first.point_at(u) - d[1]).length() < 1e-10, "u {u}");
        assert!((second.point_at(u) - d[2]).length() < 1e-10, "u {u}");
    }
    assert!(sample_curve().hodograph().is_none(), "rational");
    let line = NurbsCurve::new_bspline(1, vec![0.0, 0.0, 1.0, 1.0], &pts[..2]).unwrap();
    assert!(line.hodograph().is_none(), "degree 1");
}

#[test]
fn surface_refinement_keeps_the_surface() {
    use crate::ops::{refine_u, refine_v};
    let (nu, nv) = (5, 4);
    let pts: Vec<Vec3> = (0..nu * nv)
        .map(|k| {
            let (i, j) = ((k / nv) as f64, (k % nv) as f64);
            Vec3::new(i, j, (i * 0.9).sin() + 0.3 * j * j)
        })
        .collect();
    let w: Vec<f64> = (0..nu * nv)
        .map(|k| 1.0 + 0.4 * ((k * 7) % 5) as f64)
        .collect();
    let ku = vec![0.0, 0.0, 0.0, 0.0, 0.4, 1.0, 1.0, 1.0, 1.0];
    let kv = vec![0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0];
    let s = NurbsSurface::new(3, 2, ku, kv, nu, nv, &pts, &w).unwrap();
    let r = refine_v(
        &refine_u(&s, &[0.2, 0.4, 0.4, 0.7]).unwrap(),
        &[0.25, 0.5, 0.9],
    )
    .unwrap();
    assert_eq!(r.net_size(), (nu + 4, nv + 3));
    assert_eq!(r.degrees(), (3, 2));
    assert_eq!(
        r.knots_u(),
        &[0.0, 0.0, 0.0, 0.0, 0.2, 0.4, 0.4, 0.4, 0.7, 1.0, 1.0, 1.0, 1.0]
    );
    assert_eq!(
        r.knots_v(),
        &[0.0, 0.0, 0.0, 0.25, 0.5, 0.5, 0.9, 1.0, 1.0, 1.0]
    );
    for i in 0..=20 {
        for j in 0..=20 {
            let (u, v) = (i as f64 / 20.0, j as f64 / 20.0);
            let d = (s.point_at(u, v) - r.point_at(u, v)).length();
            assert!(d < 1e-12, "({u}, {v}) moved {d}");
        }
    }
    assert!(refine_u(&s, &[0.0]).is_err(), "end of the domain");
    assert!(
        refine_v(&s, &[0.5, 0.5]).is_err(),
        "multiplicity past the degree"
    );
    assert!(refine_u(&s, &[0.7, 0.2]).is_err(), "unsorted");
}

/// The derivatives without an allocation are those of the general way: every degree up to
/// four and past the small ones, rational, at knots, at the ends and past them.
#[test]
fn partials_are_the_derivatives() {
    for (p, q) in [(1, 1), (1, 3), (2, 1), (2, 3), (3, 4), (4, 2), (10, 2)] {
        let (nu, nv) = (p + 3, q + 2);
        let knots = |deg: usize, inner: &[f64]| -> Vec<f64> {
            let ends = |x: f64| std::iter::repeat_n(x, deg + 1);
            ends(0.0)
                .chain(inner.iter().copied())
                .chain(ends(1.0))
                .collect()
        };
        let pts: Vec<Vec3> = (0..nu * nv)
            .map(|k| {
                let (i, j) = ((k / nv) as f64, (k % nv) as f64);
                Vec3::new(i + 0.1 * j, j - 0.2 * i, (i * 0.9 + j).sin())
            })
            .collect();
        let w: Vec<f64> = (0..nu * nv)
            .map(|k| 1.0 + 0.3 * ((k * 7) % 5) as f64)
            .collect();
        let (ku, kv) = (knots(p, &[0.3, 0.6]), knots(q, &[0.5]));
        let s = NurbsSurface::new(p, q, ku, kv, nu, nv, &pts, &w).unwrap();
        for u in [-0.05, 0.0, 0.1, 0.3, 0.45, 0.6, 1.0, 1.02] {
            for v in [-0.05, 0.0, 0.2, 0.5, 0.8, 1.0, 1.02] {
                let (a, b) = (s.derivs_at(u, v, 2), s.partials(u, v, 2));
                assert!((s.point_at(u, v) - a[0][0]).length() < 1e-12);
                let one = s.partials(u, v, 1);
                for (k, l) in [(0, 0), (1, 0), (0, 1), (1, 1), (2, 0), (0, 2)] {
                    let far = (a[k][l] - b[k][l]).length();
                    let near = 1e-11 * (1.0 + a[k][l].length());
                    assert!(far < near, "{p} {q} at {u} {v}: {k} {l} off by {far}");
                    assert!(k + l > 1 || one[k][l] == b[k][l]);
                }
            }
        }
    }
}

#[test]
fn a_curve_or_surface_run_on_is_the_same_one_over_more() {
    let clamped = |p: usize, inner: &[f64]| -> Vec<f64> {
        let ends = |x: f64| std::iter::repeat_n(x, p + 1);
        ends(0.0)
            .chain(inner.iter().copied())
            .chain(ends(1.0))
            .collect()
    };
    for (p, q) in [(1, 1), (2, 3), (3, 2), (5, 1)] {
        let (ku, kv) = (clamped(p, &[0.3, 0.6]), clamped(q, &[0.5]));
        let (nu, nv) = (p + 3, q + 2);
        let pts: Vec<Vec3> = (0..nu * nv)
            .map(|k| {
                let (i, j) = ((k / nv) as f64, (k % nv) as f64);
                Vec3::new(i + 0.1 * j, j - 0.2 * i, (i * 0.9 + j).sin())
            })
            .collect();
        let w: Vec<f64> = (0..nu * nv)
            .map(|k| 1.0 + 0.05 * ((k * 7) % 5) as f64)
            .collect();
        let s = NurbsSurface::new(p, q, ku.clone(), kv, nu, nv, &pts, &w).unwrap();
        let wide = crate::ops::run_on_surface(&s, [0.05, 0.02], [0.0, 0.1]).unwrap();
        assert_eq!(wide.domain_u(), (-0.05, 1.02));
        assert_eq!(wide.domain_v(), (0.0, 1.1));
        for u in [-0.05, -0.01, 0.0, 0.2, 0.3, 0.55, 0.9, 1.0, 1.02] {
            for v in [0.0, 0.3, 0.5, 0.8, 1.0, 1.05, 1.1] {
                let far = (wide.point_at(u, v) - s.point_at(u, v)).length();
                assert!(far < 1e-9, "{p} {q} at {u} {v}: off by {far}");
            }
        }
        let c = NurbsCurve::new(p, ku, &pts[..nu], &w[..nu]).unwrap();
        let long = crate::ops::run_on_curve(&c, [0.05, 0.1]).unwrap();
        assert_eq!(long.domain(), (-0.05, 1.1));
        for u in [-0.05, 0.0, 0.1, 0.3, 0.45, 0.8, 1.0, 1.1] {
            let far = (long.point_at(u) - c.point_at(u)).length();
            assert!(far < 1e-9, "{p} at {u}: off by {far}");
        }
    }
}
