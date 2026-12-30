use super::*;
use crate::tess::{tessellate_part, TessParams};

fn measure(p: &Part) -> (f64, bool, usize) {
    let (mut m, rep) = tessellate_part(
        p,
        &TessParams {
            deflection: 0.002,
            max_angle: 0.1,
            refine: true,
        },
    );
    let v = m.signed_volume();
    m.weld(1e-6);
    (v, m.is_watertight(), rep.failed_faces)
}

/// The outline as points, dense enough to be off by next to nothing.
fn points(segs: &[Seg]) -> Vec<P2> {
    let mut out = Vec::new();
    for s in segs {
        let n = 24;
        for k in 0..n {
            let u = k as f64 / n as f64;
            out.push(match s {
                Seg::Arc { c, r, a0, a1 } => {
                    let a = a0 + (a1 - a0) * u;
                    [c[0] + r * a.cos(), c[1] + r * a.sin()]
                }
                Seg::Line(a, b) => [a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u],
                Seg::Free(c) => {
                    let p = c.point_at(u);
                    [p.x, p.y]
                }
            });
        }
    }
    out
}

fn area(p: &[P2]) -> f64 {
    let n = p.len();
    0.5 * (0..n)
        .map(|i| p[i][0] * p[(i + 1) % n][1] - p[(i + 1) % n][0] * p[i][1])
        .sum::<f64>()
}

/// How deep `q` lies inside the outline (below 0: outside, by that much).
fn deep(outline: &[P2], q: P2) -> f64 {
    let n = outline.len();
    let (mut near, mut odd) = (f64::MAX, false);
    for i in 0..n {
        let (a, b) = (outline[i], outline[(i + 1) % n]);
        let d = [b[0] - a[0], b[1] - a[1]];
        let w = [q[0] - a[0], q[1] - a[1]];
        let t =
            ((w[0] * d[0] + w[1] * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-300)).clamp(0.0, 1.0);
        near = near.min((w[0] - t * d[0]).hypot(w[1] - t * d[1]));
        if (a[1] > q[1]) != (b[1] > q[1]) && q[0] < a[0] + (q[1] - a[1]) / (b[1] - a[1]) * d[0] {
            odd = !odd;
        }
    }
    if odd {
        near
    } else {
        -near
    }
}

fn outline(t: &Teeth, ring: bool) -> Vec<P2> {
    match ring {
        true => points(&round_all(
            &inside(t).unwrap(),
            t.count,
            t.ring_radii().0,
            true,
        )),
        false => points(&round_all(
            &outside(t).unwrap(),
            t.count,
            t.tip_radius(),
            false,
        )),
    }
}

#[test]
fn the_flank_is_an_involute_of_the_right_thickness() {
    for (count, shift, lay) in [
        (17u32, 0.0, 0.0),
        (40, 0.3, 0.0),
        (25, -0.2, 0.35),
        (9, 0.5, 0.0),
        (8, 0.0, 0.0),
    ] {
        let t = Teeth {
            shift,
            lay: if lay == 0.0 {
                Lay::Straight
            } else {
                Lay::Helical(lay)
            },
            ..Teeth::new(count, 2.0)
        };
        let (r, rb, (m, at)) = (t.pitch_radius(), t.base_radius(), t.across());
        let half = outside(&t).unwrap();
        let Some(Seg::Free(flank)) = half.segs.last() else {
            panic!()
        };
        let inv = |a: f64| a.tan() - a;
        for k in 0..=20 {
            let p = flank.point_at(k as f64 / 20.0);
            let (rr, a) = (p.x.hypot(p.y), p.y.atan2(p.x));
            // half the space: half the pitch less half the tooth, wider the farther out
            let tooth = (0.5 * PI * m
                + 2.0 * shift * 2.0 * 20f64.to_radians().tan() / t.lay.angle().cos())
                / (2.0 * r);
            let want = PI / count as f64 - tooth - inv(at) + inv((rb / rr).min(1.0).acos());
            assert!(
                (a - want).abs() * rr < 1e-5,
                "{count} {shift}: {a} {want} at {rr}"
            );
        }
        // the outline is closed, goes on without a corner at the joint unless undercut
        let all = round_all(&half, count, t.tip_radius(), false);
        for k in 0..all.len() {
            let (a, b) = (all[k].ends()[1], all[(k + 1) % all.len()].ends()[0]);
            assert!((a[0] - b[0]).hypot(a[1] - b[1]) < 1e-6, "{k}: {a:?} {b:?}");
        }
        assert_eq!(
            shift < t.least_shift(),
            matches!(count, 8 | 9 if shift < 0.5) || count == 17 && t.least_shift() > 0.0,
            "{count}: {}",
            t.least_shift()
        );
    }
}

#[test]
fn gears_run_together_without_a_gap_and_without_cutting_in() {
    let t = |count, shift| Teeth {
        shift,
        ..Teeth::new(count, 3.0)
    };
    for (a, b, ring) in [
        (t(17, 0.0), t(31, 0.0), false),
        (t(12, 0.4), t(20, 0.1), false),
        (t(18, 0.3), t(18, 0.2), false),
        (t(19, 0.0), t(60, 0.0), true),
        (t(17, 0.2), t(51, 0.35), true),
        (t(30, 0.0), t(36, 0.0), true),
    ] {
        let (mut a, mut b) = (a, b);
        let apart = distance(&a, &b, ring).unwrap();
        let p = pair(&a, &b, ring, 20.0, apart).unwrap();
        assert!(p.play.abs() < 1e-9 && p.contact[0] > 1.1, "{p:?}");
        // tips that would run into the other's fillet are taken shorter
        assert_eq!(p.too_long[1] > 0.0, ring, "{p:?}");
        (a.shorter, b.shorter) = (p.too_long[0], p.too_long[1]);
        assert!(pair(&a, &b, ring, 20.0, apart)
            .unwrap()
            .too_long
            .iter()
            .all(|v| *v < 1e-9));
        assert_eq!(p.foul, b.count == 36);
        let (pa, pb) = (outline(&a, false), outline(&b, ring));
        let ratio = a.count as f64 / b.count as f64;
        let mut worst = f64::MIN;
        let start = turned(&b, ring);
        for k in 0..12 {
            // the pair as it turns
            let u = TAU / a.count as f64 * k as f64 / 12.0;
            let (ua, ub) = (u, start + if ring { u * ratio } else { -u * ratio });
            let there = |q: &P2| {
                let (s, c) = ub.sin_cos();
                let p = [
                    q[0] * c - q[1] * s + if ring { -apart } else { apart },
                    q[0] * s + q[1] * c,
                ];
                let (s, c) = (-ua).sin_cos();
                [p[0] * c - p[1] * s, p[0] * s + p[1] * c]
            };
            let moved: Vec<P2> = pb.iter().map(there).collect();
            let into = moved.iter().map(|q| deep(&pa, *q)).fold(f64::MIN, f64::max);
            let other = match ring {
                true => pa
                    .iter()
                    .map(|q| -deep(&moved, *q))
                    .fold(f64::MIN, f64::max),
                false => pa.iter().map(|q| deep(&moved, *q)).fold(f64::MIN, f64::max),
            };
            let most = into.max(other);
            assert!(
                most > -8e-3,
                "{} {} {ring}: {most} between at {k}",
                a.count,
                b.count
            );
            worst = worst.max(most);
        }
        // (two that foul do cut into each other)
        assert_eq!(
            worst > 3e-3,
            p.foul,
            "{} {} {ring}: {worst} in",
            a.count,
            b.count
        );
    }
}

#[test]
fn a_gear_is_closed_and_has_its_outlines_volume() {
    let blank = Blank {
        width: 12.0,
        ..Default::default()
    };
    for lay in [
        Lay::Straight,
        Lay::Helical(0.3),
        Lay::Helical(-0.3),
        Lay::Double(0.45),
    ] {
        for count in [9, 24] {
            let t = Teeth {
                lay,
                shift: 0.1,
                ..Teeth::new(count, 2.0)
            };
            let g = gear(&t, &blank).unwrap();
            let (v, closed, bad) = measure(&g);
            let want = area(&outline(&t, false)) * 12.0;
            assert!(closed && bad == 0, "{lay:?} {count}: open, {bad} failed");
            assert!((v / want - 1.0).abs() < 1e-3, "{lay:?} {count}: {v} {want}");
        }
    }
}

#[test]
fn hubs_bores_and_keyways() {
    let t = Teeth::new(30, 2.0);
    let b = Blank {
        width: 15.0,
        bore: 20.0,
        hub: 36.0,
        out: [0.0, 10.0],
        key: [6.0, 22.8],
    };
    let (v, closed, bad) = measure(&gear(&t, &b).unwrap());
    assert!(closed && bad == 0);
    let r = 10.0f64;
    let x = (r * r - 9.0f64).sqrt();
    let way = 6.0 * (12.8 - x) - (r * r * (3.0f64 / 10.0).asin() - 3.0 * x);
    let want =
        area(&outline(&t, false)) * 15.0 + PI * 18.0f64.powi(2) * 10.0 - (PI * r * r + way) * 25.0;
    assert!((v / want - 1.0).abs() < 1e-3, "{v} {want}");
    for out in [[4.0, 0.0], [4.0, 6.0]] {
        let (_, closed, bad) = measure(
            &gear(
                &t,
                &Blank {
                    out,
                    key: [0.0; 2],
                    ..b
                },
            )
            .unwrap(),
        );
        assert!(closed && bad == 0, "{out:?}");
    }
    assert_eq!(
        gear(&t, &Blank { bore: 56.0, ..b }).unwrap_err(),
        GearError::Body
    );
    assert_eq!(
        gear(
            &Teeth {
                shift: 1.6,
                ..Teeth::new(10, 2.0)
            },
            &b
        )
        .unwrap_err(),
        GearError::Pointed
    );
}

#[test]
fn rings_and_racks() {
    for lay in [Lay::Straight, Lay::Helical(0.25)] {
        let t = Teeth {
            lay,
            ..Teeth::new(48, 2.0)
        };
        let (v, closed, bad) = measure(&ring(&t, 10.0, 116.0).unwrap());
        let want = (PI * 58.0f64.powi(2) - area(&outline(&t, true))) * 10.0;
        assert!(
            closed && bad == 0 && (v / want - 1.0).abs() < 1e-3,
            "{lay:?}: {v} {want}"
        );
        let t = Teeth {
            lay,
            ..Teeth::new(7, 2.0)
        };
        let (v, closed, bad) = measure(&rack(&t, 10.0, 8.0).unwrap());
        // each pitch: a tooth over the pitch line, a rounded space below it
        let (m, tan) = (2.0f64, 20f64.to_radians().tan());
        let tooth = 0.5 * PI * m * m - tan * m * m;
        let sharp = 0.5 * PI * m * 1.25 * m - tan * (1.25 * m).powi(2);
        // (what a round leaves in a corner of 110 degrees)
        let half = 35f64.to_radians();
        let corner = 2.0 * (0.38 * m).powi(2) * (half.tan() - half);
        let want = 7.0 * (PI * m * 8.0 + tooth - sharp + corner) * 10.0 / t.lay.angle().cos();
        assert!(
            closed && bad == 0 && (v / want - 1.0).abs() < 1e-3,
            "{lay:?}: {v} {want}"
        );
    }
}

#[test]
fn a_worm_is_a_gear_of_few_teeth() {
    // two starts, a pitch circle of 40, an axial module of 4
    let lean = (2.0f64 * 4.0 / 40.0).atan();
    let t = Teeth {
        lay: Lay::Helical(FRAC_PI_2 - lean),
        ..Teeth::new(2, 4.0 * lean.cos())
    };
    assert!((t.pitch_radius() - 20.0).abs() < 1e-9);
    assert!((t.lead() - 2.0 * PI * 4.0).abs() < 1e-9);
    let (v, closed, bad) = measure(
        &gear(
            &t,
            &Blank {
                width: 50.0,
                ..Default::default()
            },
        )
        .unwrap(),
    );
    assert!(closed && bad == 0, "{closed} {bad}");
    let (lo, hi) = (
        PI * t.root_radius().powi(2) * 50.0,
        PI * t.tip_radius().powi(2) * 50.0,
    );
    assert!(v > lo && v < hi, "{lo} {v} {hi}");
    // one start: a thread as flat as they come, every wall the right way round
    let t = wheel::worm(1, 2.0, 22.4, false);
    let one = |width: f64| {
        measure(
            &gear(
                &t,
                &Blank {
                    width,
                    ..Default::default()
                },
            )
            .unwrap(),
        )
    };
    let ((v, closed, bad), (long, ..)) = (one(12.0), one(36.0));
    let (lo, hi) = (
        PI * t.root_radius().powi(2) * 12.0,
        PI * t.tip_radius().powi(2) * 12.0,
    );
    assert!(closed && bad == 0 && v > lo && v < hi, "{lo} {v} {hi}");
    assert!((long / v - 3.0).abs() < 1e-3, "{v} {long}");
}

#[test]
fn bevel_gears_run_together_and_are_closed() {
    use super::bevel::{beside, bevel, cones, outline, Bevel};
    let right = 0.5 * PI;
    for (z, between, shift) in [
        ([20u32, 30], right, 0.0),
        ([16, 48], right, 0.3),
        ([18, 18], right, 0.0),
        ([20, 25], 1.1, 0.0),
    ] {
        let cone = cones(z[0], z[1], between);
        let of = |k: usize| Bevel {
            teeth: Teeth {
                shift: if k == 0 { shift } else { -shift },
                ..Teeth::new(z[k], 3.0)
            },
            cone: cone[k],
        };
        let (a, b) = (of(0), of(1));
        assert!((a.long() - b.long()).abs() < 1e-9 * a.long());
        // seen from the point where the axes meet, on a plane square to the pitch line: great
        // circles are straight there
        let p = Vec3::new(a.cone.sin(), 0.0, a.cone.cos());
        let (e1, e2) = (
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(a.cone.cos(), 0.0, -a.cone.sin()),
        );
        let near = |all: &[Vec3], x: &Xform| -> Vec<P2> {
            let long = a.long();
            let seen = all.iter().map(|q| x.point(*q)).map(|q| {
                let d = q.dot(p).max(0.05);
                [q.dot(e1) / d * long, q.dot(e2) / d * long]
            });
            seen.collect()
        };
        let z_axis = Vec3::new(0.0, 0.0, 1.0);
        let (oa, ob) = (outline(&a), outline(&b));
        let mut worst = f64::MIN;
        for k in 0..12 {
            let u = TAU / z[0] as f64 * k as f64 / 12.0;
            let turn = |by: f64| Xform::rotation_about(z_axis, by);
            let pa = near(&oa, &turn(u));
            // (its axis looks the other way across the pitch line: it turns against the first)
            let pb = near(
                &ob,
                &turn(-u * z[0] as f64 / z[1] as f64).then(&beside(&b, between)),
            );
            let close = |all: &[P2]| -> Vec<P2> {
                all.iter()
                    .copied()
                    .filter(|q| q[0].hypot(q[1]) < 12.0)
                    .collect()
            };
            let into = close(&pb)
                .iter()
                .map(|q| deep(&pa, *q))
                .fold(f64::MIN, f64::max);
            let other = close(&pa)
                .iter()
                .map(|q| deep(&pb, *q))
                .fold(f64::MIN, f64::max);
            let most = into.max(other);
            assert!(most > -8e-3, "{z:?}: {most} between at {k}");
            worst = worst.max(most);
        }
        assert!(worst < 4e-3, "{z:?}: {worst} in");
        for (g, bore) in [(a, 12.0), (b, 16.0)] {
            let blank = Blank {
                width: 14.0,
                bore,
                hub: 26.0,
                out: [0.0, 8.0],
                key: [0.0; 2],
            };
            let (v, closed, bad) = measure(&bevel(&g, &blank, 6.0).unwrap());
            assert!(closed && bad == 0 && v > 0.0, "{z:?}: {closed} {bad} {v}");
        }
    }
}

#[test]
fn a_worm_wheel_holds_its_worm() {
    use super::wheel::{wheel, worm, Wheel};
    for (starts, left) in [(1, false), (2, true)] {
        let t = worm(starts, 4.0, 40.0, left);
        let w = Wheel {
            worm: t,
            count: 40,
            apart: 100.0,
            thinner: 0.0,
        };
        assert!(w.shift().abs() < 1e-9, "{}", w.shift());
        let b = Blank {
            width: 28.0,
            bore: 30.0,
            ..Default::default()
        };
        let part = wheel(&w, &b).unwrap();
        let (v, closed, bad) = measure(&part);
        assert!(
            closed && bad == 0 && v > 0.0,
            "{starts}: {closed} {bad} {v}"
        );
        // the worm in its place, a thread in the wheel's space: nothing of it in the teeth, and
        // it touches them on both sides
        let own = gear(
            &t,
            &Blank {
                width: 60.0,
                ..Default::default()
            },
        )
        .unwrap();
        let start = std::f64::consts::TAU * 30.0 / t.lead();
        let z = Vec3::new(0.0, 0.0, 1.0);
        let to = Frame {
            o: Vec3::new(100.0, -30.0, 14.0),
            x: Vec3::new(-1.0, 0.0, 0.0),
            y: Vec3::new(0.0, 0.0, 1.0),
            z: Vec3::new(0.0, 1.0, 0.0),
        };
        let own = own.transformed(
            &Xform::rotation_about(z, -start).then(&Xform::from_frames(&Frame::world(), &to)),
        );
        let (m, _) = tessellate_part(
            &own,
            &TessParams {
                deflection: 0.002,
                max_angle: 0.1,
                refine: true,
            },
        );
        let points: Vec<Vec3> = (0..m.triangles.len())
            .flat_map(|t| m.triangle_vertices(t))
            .collect();
        let points: Vec<Vec3> = points
            .into_iter()
            .filter(|p| p.z > 0.2 && p.z < 27.8 && p.x < 84.0)
            .collect();
        let (off, _) = crate::deviation::distances(&part, &points);
        let (lo, hi) = off
            .iter()
            .fold((f64::MAX, f64::MIN), |(l, h), d| (l.min(*d), h.max(*d)));
        println!("{starts}: {} points, off {lo} to {hi}", points.len());
        assert!(lo > -8e-3 && lo < 5e-3, "{starts}: {lo}");
    }
}
