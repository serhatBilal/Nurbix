use crate::primitives::*;
use crate::tess::*;
use std::f64::consts::{PI, TAU};

#[test]
fn box_tessellates_exactly_and_watertight() {
    let part = box_part(2.0, 3.0, 4.0);
    let (mut m, rep) = tessellate_part(&part, &TessParams::for_part(&part));
    assert_eq!(rep.failed_faces, 0);
    assert_eq!(m.triangles.len(), 12);
    assert!(
        (m.signed_volume() - 24.0).abs() < 1e-9,
        "{}",
        m.signed_volume()
    );
    assert!((m.surface_area() - 52.0).abs() < 1e-9);
    m.weld(1e-9);
    assert!(m.is_watertight());
}

#[test]
fn cylinder_with_seam_is_watertight_and_accurate() {
    let (r, h) = (1.5, 4.0);
    let part = cylinder_part(r, h);
    let (mut m, rep) = tessellate_part(&part, &TessParams::for_part(&part));
    assert_eq!(rep.failed_faces, 0);
    let exact = PI * r * r * h;
    assert!(
        (m.signed_volume() - exact).abs() / exact < 4e-3,
        "{} vs {exact}",
        m.signed_volume()
    );
    let area = 2.0 * PI * r * h + 2.0 * PI * r * r;
    assert!((m.surface_area() - area).abs() / area < 4e-3);
    m.weld(1e-9);
    assert!(m.is_watertight(), "cylinder mesh must be closed");
    // normals are unit and consistent with triangle orientation
    assert!(m.normals.is_empty()); // weld drops normals
}

#[test]
fn cylinder_normals_point_outward() {
    let part = cylinder_part(1.0, 2.0);
    let (m, _) = tessellate_part(&part, &TessParams::for_part(&part));
    for (t, tri) in m.triangles.iter().enumerate() {
        let c = (m.vertices[tri[0] as usize]
            + m.vertices[tri[1] as usize]
            + m.vertices[tri[2] as usize])
            / 3.0;
        let n = m.face_normal(t).unwrap();
        let vn = m.normals[tri[0] as usize];
        assert!(n.dot(vn) > 0.9, "geometric and shading normals agree");
        // outward from the axis for side triangles, along ±z for caps
        let outward = if c.z.abs() < 1e-9 || (c.z - 2.0).abs() < 1e-9 {
            n.z.abs() > 0.99
        } else {
            n.dot(nurbix_nurbs::Vec3::new(c.x, c.y, 0.0)) > 0.0
        };
        assert!(outward);
    }
}

#[test]
fn tilted_cylinder_is_watertight_for_many_orientations() {
    use crate::geom::Frame;
    use nurbix_nurbs::Vec3;
    for (i, axis) in [
        Vec3::new(0.57922796534, 0.57922796534, 0.573576436351),
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, -1.0, 0.2),
        Vec3::new(-0.3, 0.2, -1.0),
    ]
    .into_iter()
    .enumerate()
    {
        let f = Frame::new(
            Vec3::new(207.6, 55.8, 184.9),
            axis,
            Vec3::new(
                std::f64::consts::FRAC_1_SQRT_2,
                -std::f64::consts::FRAC_1_SQRT_2,
                0.0,
            ),
        );
        let part = cylinder_part_in(f, 25.0, 30.0);
        let (mut m, rep) = tessellate_part(&part, &TessParams::for_part(&part));
        assert_eq!(rep.failed_faces, 0);
        let side = m.triangles.len();
        m.weld(1e-6);
        assert!(m.is_watertight(), "orientation {i}: {side} triangles");
        let exact = PI * 25.0 * 25.0 * 30.0;
        assert!(
            (m.signed_volume() - exact).abs() / exact < 5e-3,
            "orientation {i}"
        );
    }
}

fn check_solid(part: &crate::topo::Part, exact: f64, tol: f64) {
    let (mut m, rep) = tessellate_part(part, &TessParams::for_part(part));
    assert_eq!(rep.failed_faces, 0, "{}: {:?}", part.name, rep.failures);
    let v = m.signed_volume();
    assert!(
        (v - exact).abs() / exact < tol,
        "{}: volume {v} vs {exact}",
        part.name
    );
    m.weld(1e-7);
    assert!(m.is_watertight(), "{} must be closed", part.name);
}

#[test]
fn cone_sphere_torus_parts() {
    let (r, h) = (2.0, 3.0);
    check_solid(&cone_part(r, h), PI * r * r * h / 3.0, 5e-3);
    check_solid(&sphere_part(1.5), 4.0 / 3.0 * PI * 1.5f64.powi(3), 2e-2);
    check_solid(
        &torus_part(3.0, 0.75),
        2.0 * PI * PI * 3.0 * 0.75 * 0.75,
        2e-2,
    );
}

#[test]
fn extruded_profiles_have_exact_volume_and_are_closed() {
    use crate::profile::*;
    let cases: Vec<(&str, Profile, f64)> = vec![
        ("rect", Profile::rectangle(4.0, 3.0), 12.0),
        ("circle", Profile::circle([1.0, 2.0], 1.5), PI * 2.25),
        (
            "rounded",
            Profile::rounded_rectangle(6.0, 4.0, 1.0),
            24.0 - (4.0 - PI),
        ),
        ("slot", Profile::slot(8.0, 2.0), 6.0 * 2.0 + PI),
        ("hex", Profile::polygon(6, 2.0), 1.5 * 3f64.sqrt() * 4.0),
        (
            "rect-hole",
            Profile::rectangle(10.0, 8.0).with_circular_hole([5.0, 4.0], 2.0),
            80.0 - 4.0 * PI,
        ),
    ];
    for (name, prof, area) in cases {
        assert!(
            (prof.area() - area).abs() < 1e-9,
            "{name} area {} vs {area}",
            prof.area()
        );
        let depth = 2.5;
        let part = extrude_local(&prof, depth).unwrap();
        let (mut m, rep) = tessellate_part(&part, &TessParams::for_part(&part));
        assert_eq!(rep.failed_faces, 0, "{name}: {:?}", rep.failures);
        let exact = area * depth;
        assert!(
            (m.signed_volume() - exact).abs() / exact < 8e-3,
            "{name}: volume {} vs {exact}",
            m.signed_volume()
        );
        m.weld(1e-7);
        assert!(m.is_watertight(), "{name} must be watertight");
    }
}

#[test]
fn extrude_respects_plane_and_negative_depth() {
    use crate::geom::Frame;
    use crate::profile::*;
    use nurbix_nurbs::Vec3;
    let plane = Frame::new(
        Vec3::new(1.0, 2.0, 3.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(1.0, 0.0, 0.0),
    );
    let prof = Profile::rectangle(2.0, 3.0);
    let up = extrude(&prof, &plane, 4.0).unwrap();
    let down = extrude(&prof, &plane, -4.0).unwrap();
    let bounds = |p: &crate::topo::Part| {
        let (m, _) = tessellate_part(p, &TessParams::for_part(p));
        m.bounds().unwrap()
    };
    let (lo, hi) = bounds(&up);
    assert!(
        (hi.y - lo.y - 4.0).abs() < 1e-9 && (lo.y - 2.0).abs() < 1e-9,
        "{lo:?} {hi:?}"
    );
    let (lo, hi) = bounds(&down);
    assert!(
        (hi.y - 2.0).abs() < 1e-9 && (lo.y + 2.0).abs() < 1e-9,
        "{lo:?} {hi:?}"
    );
    assert!(extrude(&prof, &plane, 0.0).is_err());
    let open = Profile {
        outer: Loop2 {
            segs: vec![Seg2::Line {
                a: [0.0, 0.0],
                b: [1.0, 0.0],
            }],
        },
        holes: vec![],
    };
    assert_eq!(extrude_local(&open, 1.0).unwrap_err(), ProfileError::Open);
}

/// An arc whose ends lie on the axis, its centre beyond it (a spindle), on it (a ball) or before
/// it (an apple), turned by any angle: closed, and of the right volume. Cut through its tips, beside
/// them, or drilled along the axis, both pieces are closed and make up the whole.
#[test]
fn arcs_turned_about_an_axis_through_their_ends_are_sound() {
    use crate::profile::*;
    use crate::{boolean, primitives, Part, Xform};
    use nurbix_mesh::csg::BoolOp;
    use nurbix_nurbs::Vec3;
    let volume = |p: &Part| {
        let mut fine = TessParams::for_part(p);
        fine.deflection = 2e-3;
        let (mut m, rep) = tessellate_part(p, &fine);
        m.weld(1e-6);
        assert!(rep.failed_faces == 0 && m.is_watertight());
        m.signed_volume()
    };
    for c in [-3.0f64, -0.5, 0.0, 0.5, 3.0] {
        let h = (25.0 - c * c).sqrt();
        let a = h.atan2(-c);
        let arc = Seg2::Arc {
            center: [c, 0.0],
            r: 5.0,
            a0: -a,
            a1: a,
        };
        let back = Seg2::Line {
            a: [0.0, h],
            b: [0.0, -h],
        };
        let outer = Loop2 {
            segs: vec![arc, back],
        };
        let profile = Profile {
            outer,
            holes: Vec::new(),
        };
        // (half of x squared over dy along the arc, by the antiderivative of
        // (c + 5 cos t)^2 * 5 cos t / 2)
        let of = |t: f64| {
            let (s, c2) = (t.sin(), (2.0 * t).sin());
            let cos = s;
            let cos2 = t / 2.0 + c2 / 4.0;
            let cos3 = s - s * s * s / 3.0;
            2.5 * (c * c * cos + 10.0 * c * cos2 + 25.0 * cos3)
        };
        let area = of(a) - of(-a);
        for turn in [TAU, 2.0, PI, 4.5] {
            let part = revolve_local(&profile, ProfileAxis::Y, turn).unwrap();
            let (got, want) = (volume(&part), turn * area);
            assert!(
                (got - want).abs() < 6e-3 * want,
                "{c} {turn}: {got}, {want}"
            );
        }
        // (its seam anywhere)
        let whole = revolve_local(&profile, ProfileAxis::Y, TAU).unwrap();
        let turned = |k: usize| {
            let spin = Xform::rotation_about(Vec3::new(0.0, 1.0, 0.0), 0.7 * k as f64);
            volume(&whole.transformed(&spin))
        };
        assert!((0..9).all(|k| (turned(k) - TAU * area).abs() < 6e-3 * TAU * area));
        let wide = 5.0 + c;
        let at = |x: f64| {
            let slab = primitives::box_part(40.0, 40.0, 40.0);
            slab.transformed(&Xform::translation(Vec3::new(x, -20.0, -20.0)))
        };
        let quarter = Xform::rotation_about(Vec3::new(1.0, 0.0, 0.0), PI / 2.0);
        let drill = |x: f64| {
            let tool = primitives::cylinder_part(0.2 * wide, 40.0).transformed(&quarter);
            tool.transformed(&Xform::translation(Vec3::new(x, 20.0, 0.0)))
        };
        let tools = [at(0.0), at(0.3 * wide), drill(0.0), drill(0.4 * wide)];
        for (k, tool) in tools.iter().enumerate() {
            let ops = [BoolOp::Subtract, BoolOp::Intersect];
            let [left, taken] = ops.map(|op| volume(&boolean(&whole, tool, op).unwrap()));
            let sum = left + taken;
            let off = (sum - TAU * area).abs();
            assert!(off < 1e-2 * TAU * area, "{c}, tool {k}: {left} + {taken}");
            if k == 0 {
                assert!((left - taken).abs() < 1e-2 * sum, "{c}: {left}, {taken}");
            }
        }
    }
}

#[test]
fn revolved_profiles_match_pappus_volumes() {
    use crate::profile::*;
    let check = |name: &str, prof: Profile, axis: ProfileAxis, angle: f64, exact: f64| {
        let part = revolve_local(&prof, axis, angle).unwrap_or_else(|e| panic!("{name}: {e}"));
        let (mut m, rep) = tessellate_part(&part, &TessParams::for_part(&part));
        assert_eq!(rep.failed_faces, 0, "{name}: {:?}", rep.failures);
        let v = m.signed_volume();
        assert!(
            (v - exact).abs() / exact < 1.5e-2,
            "{name}: volume {v} vs {exact}"
        );
        m.weld(1e-7);
        assert!(m.is_watertight(), "{name} must be watertight");
    };
    // rectangle x∈[2,5], y∈[0,4] about Y: tube
    let tube = Profile {
        outer: Profile::rectangle(3.0, 4.0).outer.clone(),
        holes: vec![],
    };
    let shifted = |dx: f64, p: &Profile| Profile {
        outer: Loop2 {
            segs: p
                .outer
                .segs
                .iter()
                .map(|s| match *s {
                    Seg2::Line { a, b } => Seg2::Line {
                        a: [a[0] + dx, a[1]],
                        b: [b[0] + dx, b[1]],
                    },
                    Seg2::Arc { center, r, a0, a1 } => Seg2::Arc {
                        center: [center[0] + dx, center[1]],
                        r,
                        a0,
                        a1,
                    },
                })
                .collect(),
        },
        holes: vec![],
    };
    check(
        "tube",
        shifted(2.0, &tube),
        ProfileAxis::Y,
        TAU,
        PI * (25.0 - 4.0) * 4.0,
    );
    // quarter of the same tube
    check(
        "quarter tube",
        shifted(2.0, &tube),
        ProfileAxis::Y,
        PI / 2.0,
        PI * (25.0 - 4.0) * 4.0 / 4.0,
    );
    // solid cylinder: rectangle touching the axis
    check(
        "cylinder",
        Profile::rectangle(3.0, 4.0),
        ProfileAxis::Y,
        TAU,
        PI * 9.0 * 4.0,
    );
    // cone from a triangle with a vertex on the axis
    let tri = Profile {
        outer: Loop2 {
            segs: vec![
                Seg2::Line {
                    a: [0.0, 0.0],
                    b: [3.0, 0.0],
                },
                Seg2::Line {
                    a: [3.0, 0.0],
                    b: [0.0, 4.0],
                },
                Seg2::Line {
                    a: [0.0, 4.0],
                    b: [0.0, 0.0],
                },
            ],
        },
        holes: vec![],
    };
    check("cone", tri, ProfileAxis::Y, TAU, PI * 9.0 * 4.0 / 3.0);
    // torus from an off-axis disc
    check(
        "torus",
        Profile::circle([5.0, 0.0], 1.0),
        ProfileAxis::Y,
        TAU,
        2.0 * PI * PI * 5.0 * 1.0,
    );
    // sphere from a half disc
    let half = Profile {
        outer: Loop2 {
            segs: vec![
                Seg2::Arc {
                    center: [0.0, 0.0],
                    r: 2.0,
                    a0: -PI / 2.0,
                    a1: PI / 2.0,
                },
                Seg2::Line {
                    a: [0.0, 2.0],
                    b: [0.0, -2.0],
                },
            ],
        },
        holes: vec![],
    };
    check("sphere", half, ProfileAxis::Y, TAU, 4.0 / 3.0 * PI * 8.0);
    // revolve about X works as well
    check(
        "x-axis cylinder",
        Profile {
            outer: Profile::rectangle(4.0, 3.0).outer,
            holes: vec![],
        },
        ProfileAxis::X,
        TAU,
        PI * 9.0 * 4.0,
    );
    // a profile crossing the axis is rejected
    let crossing = Profile::rectangle(4.0, 4.0).outer;
    let shifted_left = Profile {
        outer: Loop2 {
            segs: crossing
                .segs
                .iter()
                .map(|s| match *s {
                    Seg2::Line { a, b } => Seg2::Line {
                        a: [a[0] - 2.0, a[1]],
                        b: [b[0] - 2.0, b[1]],
                    },
                    o => o,
                })
                .collect(),
        },
        holes: vec![],
    };
    assert_eq!(
        revolve_local(&shifted_left, ProfileAxis::Y, TAU).unwrap_err(),
        ProfileError::Degenerate
    );
}

mod boolean_tests {
    use super::*;
    use crate::boolean::boolean;
    use crate::primitives::{box_part, cone_part, sphere_part};
    use crate::topo::Part;
    use crate::xform::Xform;
    use nurbix_mesh::csg::BoolOp;
    use nurbix_nurbs::Vec3;

    fn at(p: Part, x: f64, y: f64, z: f64) -> Part {
        p.transformed(&Xform::translation(Vec3::new(x, y, z)))
    }

    #[test]
    fn intersection_edges_of_analytic_surfaces_lie_on_both_surfaces() {
        // a bore drilled off-centre through a ball: sphere ∩ cylinder is a space curve
        let ball = sphere_part(5.0);
        let bore = at(cylinder_part(2.0, 14.0), 2.0, 0.5, -7.0);
        let drilled = boolean(&ball, &bore, BoolOp::Subtract).unwrap();
        let mut checked = 0;
        for e in drilled.edges() {
            // the curve the cut found, whatever form it is kept in
            let pts = e.polyline(0.01);
            let faces: Vec<_> = drilled
                .faces
                .iter()
                .filter(|f| {
                    f.loops.iter().any(|l| {
                        l.coedges
                            .iter()
                            .any(|c| std::sync::Arc::ptr_eq(&c.edge, &e))
                    })
                })
                .collect();
            if faces.len() != 2 {
                continue;
            }
            for p in pts.iter() {
                for f in &faces {
                    let (u, v) = f.surface.inverse(*p, None);
                    let d = (f.surface.point(u, v) - *p).length();
                    // vertices shared with other edges keep their mesh position
                    assert!(d < 0.02, "edge point {d} off its surface");
                    checked += 1;
                }
            }
        }
        assert!(checked > 20, "{checked}");
    }

    #[test]
    fn a_round_far_from_a_cut_keeps_its_tangent_borders_and_its_tube() {
        use crate::geom::Surface;
        use crate::profile::*;
        // three quarters of a thick ring (radii 28 to 40, 6 high) whose top outer rim is
        // rounded off (r 0.8): a torus touching the top plane and the outer cylinder. A pocket
        // cut in the top far from the round has every face rebuilt from the cut's mesh
        let (a, rr, h, r) = (28.0, 40.0, 6.0, 0.8);
        let ring = Profile {
            outer: Loop2 {
                segs: vec![
                    Seg2::Line {
                        a: [a, 0.0],
                        b: [rr, 0.0],
                    },
                    Seg2::Line {
                        a: [rr, 0.0],
                        b: [rr, h - r],
                    },
                    Seg2::Arc {
                        center: [rr - r, h - r],
                        r,
                        a0: 0.0,
                        a1: PI / 2.0,
                    },
                    Seg2::Line {
                        a: [rr - r, h],
                        b: [a, h],
                    },
                    Seg2::Line {
                        a: [a, h],
                        b: [a, 0.0],
                    },
                ],
            },
            holes: vec![],
        };
        let part = revolve_local(&ring, ProfileAxis::Y, 1.5 * PI).unwrap();
        let pocket = at(box_part(2.0, 2.0, 2.0), 30.0, h - 1.0, -1.0);
        let cut = boolean(&part, &pocket, BoolOp::Subtract).unwrap();
        let round = |f: &crate::topo::Face| matches!(f.surface, Surface::Torus { .. });
        // where the round meets the top, its border stays on the circle they touch along (the
        // rebuilt chain was relaxed and pulled onto both faces, which only slid along the
        // contact: 0.1 mm inwards, the round's face reaching past it)
        let mut checked = 0;
        for f in cut.faces.iter().filter(|f| round(f)) {
            for c in f.loops.iter().flat_map(|l| &l.coedges) {
                for p in c.edge.polyline(1e-3) {
                    // (on the top itself: the round's end arcs come near it too)
                    if (p.y - h).abs() < 1e-9 && p.x.hypot(p.z) > rr - r - 0.5 {
                        let off = p.x.hypot(p.z) - (rr - r);
                        assert!(off.abs() < 1e-9, "border {off} off the tangent circle");
                        checked += 1;
                    }
                }
            }
        }
        assert!(checked > 20, "{checked}");
        // and it is tessellated along its tube, within the deflection everywhere (its lattice
        // cells are some thirty times longer round the ring than round the tube: Delaunay in
        // true proportions joined points far apart, chords cutting through the tube)
        let params = TessParams::for_part(&cut);
        // (the round is no worse than it was before the cut: where the cut is made on the
        // faces themselves it is the very face of the ring, tessellated as that was)
        let before = {
            let (m, tags, _) = tessellate_part_tagged(&part, &params);
            let mut worst: f64 = 0.0;
            for (t, &f) in m.triangles.iter().zip(&tags) {
                let face = &part.faces[f as usize];
                if !round(face) {
                    continue;
                }
                let [p, q, s] = t.map(|i| m.vertices[i as usize]);
                let g = (p + q + s) / 3.0;
                let (u, v) = face.surface.inverse(g, None);
                worst = worst.max((face.surface.point(u, v) - g).length());
            }
            worst
        };
        let allowed = params.deflection.max(before * (1.0 + 1e-9));
        let (m, tags, rep) = tessellate_part_tagged(&cut, &params);
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        let mut area = 0.0;
        for (t, &f) in m.triangles.iter().zip(&tags) {
            let face = &cut.faces[f as usize];
            if !round(face) {
                continue;
            }
            let [p, q, s] = t.map(|i| m.vertices[i as usize]);
            area += (q - p).cross(s - p).length() * 0.5;
            let g = (p + q + s) / 3.0;
            let (u, v) = face.surface.inverse(g, None);
            let sag = (face.surface.point(u, v) - g).length();
            assert!(sag <= allowed, "{sag} > {allowed}");
        }
        let exact = 1.5 * PI * r * ((rr - r) * PI / 2.0 + r);
        assert!((area - exact).abs() < 1e-2 * exact, "{area} vs {exact}");
    }

    fn solid_volume(p: &Part) -> f64 {
        let (mut m, rep) = tessellate_part(p, &TessParams::for_part(p));
        assert_eq!(
            rep.failed_faces, 0,
            "result must tessellate: {:?}",
            rep.failures
        );
        let v = m.signed_volume();
        m.weld(1e-6);
        assert!(m.is_watertight(), "result B-Rep must tessellate watertight");
        v
    }

    #[test]
    fn box_minus_cylinder_is_a_proper_b_rep() {
        let plate = box_part(10.0, 10.0, 2.0);
        let pin = at(cylinder_part(2.0, 4.0), 5.0, 5.0, -1.0);
        let r = boolean(&plate, &pin, BoolOp::Subtract).unwrap();
        assert_eq!(
            r.faces.len(),
            7,
            "six plate faces (two with a hole loop) + the bore"
        );
        let holed = r.faces.iter().filter(|f| f.loops.len() == 2).count();
        assert_eq!(
            holed, 3,
            "top and bottom keep an outer + hole loop; the bore has two circles"
        );
        let exact = 200.0 - PI * 4.0 * 2.0;
        let v = solid_volume(&r);
        assert!((v - exact).abs() / exact < 6e-3, "{v} vs {exact}");
        // analytic surfaces survive: the bore is still a cylinder
        assert!(r
            .faces
            .iter()
            .any(|f| matches!(f.surface, crate::geom::Surface::Cylinder { .. })));
    }

    #[test]
    fn union_and_intersection_of_boxes() {
        let a = box_part(4.0, 4.0, 4.0);
        let b = at(box_part(4.0, 4.0, 4.0), 2.0, 2.0, 2.0);
        let u = boolean(&a, &b, BoolOp::Union).unwrap();
        assert!(
            (solid_volume(&u) - 120.0).abs() < 1e-6,
            "{}",
            solid_volume(&u)
        );
        let i = boolean(&a, &b, BoolOp::Intersect).unwrap();
        assert_eq!(i.faces.len(), 6, "a 2×2×2 cube");
        assert!((solid_volume(&i) - 8.0).abs() < 1e-6);
        let d = boolean(&a, &b, BoolOp::Subtract).unwrap();
        assert!((solid_volume(&d) - 56.0).abs() < 1e-6);
        let far = at(box_part(1.0, 1.0, 1.0), 20.0, 0.0, 0.0);
        assert_eq!(
            boolean(&a, &far, BoolOp::Intersect).unwrap_err(),
            crate::boolean::BoolError::EmptyResult
        );
    }

    #[test]
    fn curved_results_chain_through_further_booleans() {
        let block = box_part(20.0, 20.0, 10.0);
        let ball = at(sphere_part(6.0), 10.0, 10.0, 10.0);
        let pocket = boolean(&block, &ball, BoolOp::Subtract).unwrap();
        let exact = 4000.0 - 0.5 * 4.0 / 3.0 * PI * 216.0;
        let v = solid_volume(&pocket);
        assert!((v - exact).abs() / exact < 1.5e-2, "{v} vs {exact}");
        assert!(pocket
            .faces
            .iter()
            .any(|f| matches!(f.surface, crate::geom::Surface::Sphere { .. })));
        // a second cut through the first result
        let bore = at(cylinder_part(2.0, 14.0), 10.0, 10.0, -2.0);
        let both = boolean(&pocket, &bore, BoolOp::Subtract).unwrap();
        let w = solid_volume(&both);
        assert!(
            w < v - 20.0 && w > v - 140.0,
            "bore removes some material: {v} → {w}"
        );
        // a cone ∩ box
        let cone = at(cone_part(5.0, 8.0), 10.0, 10.0, 1.0);
        let c = boolean(&block, &cone, BoolOp::Intersect).unwrap();
        let cv = solid_volume(&c);
        let exact_c = PI * 25.0 * 8.0 / 3.0;
        assert!((cv - exact_c).abs() / exact_c < 1.5e-2, "{cv} vs {exact_c}");
    }

    /// The conics among a part's edges: (centre, a, b) of every ellipse and circle (a = b).
    fn conics(p: &Part) -> Vec<(Vec3, f64, f64)> {
        p.edges()
            .iter()
            .filter_map(|e| match &e.curve {
                crate::geom::Curve::Circle { frame, radius } => Some((frame.o, *radius, *radius)),
                crate::geom::Curve::Ellipse { frame, a, b } => Some((frame.o, *a, *b)),
                _ => None,
            })
            .collect()
    }

    #[test]
    fn a_bore_drilled_at_a_slant_has_elliptic_rims() {
        // a 20 × 20 × 4 plate drilled through its middle by a Ø4 bore tilted 30° about x: the
        // rims on the top and bottom are ellipses of half-axes 2 / cos 30° and 2
        let plate = box_part(20.0, 20.0, 4.0);
        let tilt = 30f64.to_radians();
        let bore = cylinder_part(2.0, 16.0)
            .transformed(&Xform::translation(Vec3::new(0.0, 0.0, -8.0)))
            .transformed(&Xform::rotation_about(Vec3::new(1.0, 0.0, 0.0), tilt))
            .transformed(&Xform::translation(Vec3::new(10.0, 10.0, 2.0)));
        let r = boolean(&plate, &bore, BoolOp::Subtract).unwrap();
        let rims = conics(&r);
        assert_eq!(rims.len(), 2, "{rims:?}");
        for (c, a, b) in rims {
            assert!(
                (a - 2.0 / tilt.cos()).abs() < 1e-9 && (b - 2.0).abs() < 1e-9,
                "{a} {b}"
            );
            assert!((c.x - 10.0).abs() < 1e-9 && (c.z - 0.0).abs().min((c.z - 4.0).abs()) < 1e-9);
        }
        let exact = 1600.0 - PI * (2.0 / tilt.cos()) * 2.0 * 4.0;
        let v = solid_volume(&r);
        assert!((v - exact).abs() / exact < 2e-3, "{v} vs {exact}");
    }

    #[test]
    fn a_ball_cut_by_any_plane_has_a_circular_rim() {
        // a ball whose poles lean a little (its frame turned, its equator kept below the cut),
        // its top cut off at z = 1: the rim is the circle of radius √(25 − 1) about (0, 0, 1)
        let axis = Vec3::new(0.3, 1.0, 0.2);
        let ball = sphere_part(5.0)
            .transformed(&Xform::rotation_about(axis * (1.0 / axis.length()), 0.15));
        let top = at(box_part(12.0, 12.0, 6.0), -6.0, -6.0, 1.0);
        let r = boolean(&ball, &top, BoolOp::Subtract).unwrap();
        // (the ball's own equator, where it is kept as the circle it was, is none of them)
        let rims: Vec<_> = conics(&r)
            .into_iter()
            .filter(|(_, a, _)| (a - 5.0).abs() > 1e-6)
            .collect();
        assert!(!rims.is_empty(), "the rim is an exact circle");
        for (c, a, b) in rims {
            assert!((a - 24f64.sqrt()).abs() < 1e-9 && a == b, "{a} {b}");
            assert!((c - Vec3::new(0.0, 0.0, 1.0)).length() < 1e-9, "{c:?}");
        }
    }

    #[test]
    fn a_torus_cut_square_to_its_axis_and_through_it_has_circular_rims() {
        // a ring R 10, r 3 cut at z = 1 (the circles R ± √8) and then through its axis at x = 0
        // (the tube's circles about (0, ±10, 0))
        let ring = crate::primitives::torus_part(10.0, 3.0);
        let below = at(box_part(30.0, 30.0, 10.0), -15.0, -15.0, -9.0);
        let half = boolean(&ring, &below, BoolOp::Intersect).unwrap();
        let mut radii: Vec<f64> = conics(&half).iter().map(|c| c.1).collect();
        radii.sort_by(f64::total_cmp);
        radii.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        assert_eq!(radii.len(), 2, "{radii:?}");
        assert!((radii[0] - (10.0 - 8f64.sqrt())).abs() < 1e-9);
        assert!((radii[1] - (10.0 + 8f64.sqrt())).abs() < 1e-9);
        let side = at(box_part(15.0, 30.0, 30.0), 0.0, -15.0, -15.0);
        let quarter = boolean(&ring, &side, BoolOp::Intersect).unwrap();
        let tubes: Vec<_> = conics(&quarter);
        assert_eq!(tubes.len(), 2, "{tubes:?}");
        for (c, a, _) in tubes {
            assert!((a - 3.0).abs() < 1e-9);
            assert!(
                c.x.abs() < 1e-9 && (c.y.abs() - 10.0).abs() < 1e-9 && c.z.abs() < 1e-9,
                "{c:?}"
            );
        }
        // both close with their volumes, though the band of the first runs more than half way
        // round the tube and that of the second half way round the ring: the side a band lies
        // on is taken from its loops, not as the short way round. Below z = 1 the tube keeps
        // πr² less the cap of height 2 above it, its centroid still on the circle R (Pappus);
        // the cut through the axis keeps half the ring
        // (tessellated finely: chords 0.2 rad apart round the tube alone lose 0.7 %)
        let volume = |p: &Part| {
            let prm = TessParams {
                deflection: TessParams::for_part(p).deflection * 0.2,
                max_angle: 0.05,
                ..TessParams::for_part(p)
            };
            let (mut m, rep) = tessellate_part(p, &prm);
            assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
            let v = m.signed_volume();
            m.weld(1e-6);
            assert!(m.is_watertight());
            v
        };
        let tube = std::f64::consts::PI * 9.0 - (9.0 * (1.0f64 / 3.0).acos() - 8f64.sqrt());
        let exact = tube * 2.0 * std::f64::consts::PI * 10.0;
        let v = volume(&half);
        assert!((v - exact).abs() < 1e-3 * exact, "{v} vs {exact}");
        let exact = std::f64::consts::PI.powi(2) * 10.0 * 9.0;
        let v = volume(&quarter);
        assert!((v - exact).abs() < 1e-3 * exact, "{v} vs {exact}");
    }
}

mod boolean_edge_cases {
    use super::*;
    use crate::boolean::{boolean, BoolError};
    use crate::primitives::{box_part, sphere_part};
    use crate::topo::Part;
    use crate::xform::Xform;
    use nurbix_mesh::csg::BoolOp;
    use nurbix_nurbs::Vec3;

    fn at(p: Part, x: f64, y: f64, z: f64) -> Part {
        p.transformed(&Xform::translation(Vec3::new(x, y, z)))
    }

    fn volume(p: &Part) -> f64 {
        let (mut m, rep) = tessellate_part(p, &TessParams::for_part(p));
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        let v = m.signed_volume();
        m.weld(1e-6);
        assert!(m.is_watertight());
        v
    }

    #[test]
    fn touching_boxes_union_and_flush_cut() {
        let a = box_part(4.0, 4.0, 4.0);
        let b = at(box_part(4.0, 4.0, 4.0), 4.0, 0.0, 0.0); // shares the x = 4 face
        let u = boolean(&a, &b, BoolOp::Union).unwrap();
        assert!((volume(&u) - 128.0).abs() < 1e-6);
        // a cutter whose end faces are flush with the plate's top and bottom
        let plate = box_part(10.0, 10.0, 2.0);
        let flush = at(cylinder_part(2.0, 2.0), 5.0, 5.0, 0.0);
        let r = boolean(&plate, &flush, BoolOp::Subtract).unwrap();
        let exact = 200.0 - PI * 4.0 * 2.0;
        assert!((volume(&r) - exact).abs() / exact < 6e-3, "{}", volume(&r));
    }

    #[test]
    fn shared_corner_cut_and_nested_solids() {
        let a = box_part(6.0, 6.0, 6.0);
        // cutter aligned with a corner: only an octant overlaps
        let corner = at(box_part(6.0, 6.0, 6.0), -3.0, -3.0, -3.0);
        let r = boolean(&a, &corner, BoolOp::Subtract).unwrap();
        assert!((volume(&r) - (216.0 - 27.0)).abs() < 1e-6);
        // a sphere fully inside a box: subtract leaves a closed void (two shells)
        let ball = at(sphere_part(1.0), 3.0, 3.0, 3.0);
        let hollow = boolean(&a, &ball, BoolOp::Subtract).unwrap();
        let exact = 216.0 - 4.0 / 3.0 * PI;
        assert!(
            (volume(&hollow) - exact).abs() / exact < 1e-2,
            "{}",
            volume(&hollow)
        );
        // intersect of nested solids is the inner one
        let inner = boolean(&a, &ball, BoolOp::Intersect).unwrap();
        assert!((volume(&inner) - 4.0 / 3.0 * PI).abs() / (4.0 / 3.0 * PI) < 2e-2);
        // an open or empty operand is rejected instead of producing garbage
        let open = Part {
            faces: a.faces[..5].to_vec(),
            ..a.clone()
        };
        assert_eq!(
            boolean(&open, &ball, BoolOp::Union).unwrap_err(),
            BoolError::NotClosed("A")
        );
    }
}

#[test]
fn a_closed_nurbs_wall_with_a_seam_is_watertight() {
    use nurbix_nurbs::fit::interpolate_surface;
    use nurbix_nurbs::Vec3;
    let mut part = cylinder_part(5.0, 10.0);
    let n = 48;
    let mut grid = Vec::new();
    for i in 0..=n {
        let a = TAU * (i % n) as f64 / n as f64;
        for z in [0.0, 10.0] {
            grid.push(Vec3::new(5.0 * a.cos(), 5.0 * a.sin(), z));
        }
    }
    let surf = interpolate_surface(&grid, n + 1, 2, 3, 1).unwrap();
    part.faces[2].surface = crate::geom::Surface::nurbs(surf);
    let (mut m, rep) = tessellate_part(&part, &TessParams::for_part(&part));
    assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
    m.weld(1e-6);
    assert!(m.is_watertight(), "closed NURBS wall must be closed");
}

/// A bore wall cut by two closed 3D curves (polyline loops winding once around the axis in
/// opposite directions), as boolean results produce them.
#[test]
fn a_cylinder_band_between_two_polyline_loops_covers_its_whole_area() {
    use crate::geom::{Curve, Frame, Surface};
    use crate::topo::{CoEdge, Edge, Face, Loop};
    use nurbix_nurbs::Vec3;
    use std::sync::Arc;
    let lower: &[[f64; 3]] = &[
        [-4.330127018922194, 13.250801893773982, -2.4999999999999996],
        [-4.339492309932418, 13.223521733037314, -2.4799160686159865],
        [-4.339492309932419, 12.776478266962684, -2.4799160686159847],
        [-4.194337533786566, 12.353656848959693, -2.6939274825329846],
        [-3.9197577537986774, 12.000876740419232, -3.086068048014375],
        [-3.83022221559489, 11.942380253784103, -3.2139380484326963],
        [-3.5455079496747013, 11.756367140049043, -3.498652314352885],
        [-3.2139380484326967, 11.672402237637188, -3.83022221559489],
        [-3.1121438947755315, 11.646624457006606, -3.9014992493313145],
        [-2.6666273087855936, 11.68354101383273, -4.213453321238924],
        [-2.5000000000000004, 11.756630528031502, -4.330127018922193],
        [-2.257236826699024, 11.863116328775915, -4.443329345750447],
        [-1.9283362595977305, 12.165890630063952, -4.596698198961303],
        [-1.715567087345252, 12.55905362412496, -4.695914093401933],
        [-1.64198615120902, 13.0, -4.716714346726446],
        [-1.7155670873452518, 13.440946375875038, -4.695914093401933],
        [-1.9283362595977307, 13.834109369936046, -4.5966981989613025],
        [-2.2572368266990264, 14.136883671224089, -4.443329345750446],
        [-2.5000000000000004, 14.2433694719685, -4.330127018922193],
        [-2.666627308785589, 14.316458986167268, -4.2134533212389265],
        [-3.11214389477553, 14.353375542993394, -3.9014992493313154],
        [-3.2139380484326967, 14.32759776236281, -3.83022221559489],
        [-3.545507949674703, 14.243632859950955, -3.498652314352883],
        [-3.83022221559489, 14.057619746215899, -3.2139380484326963],
        [-3.9197577537986756, 13.999123259580772, -3.0860680480143774],
        [-4.194337533786565, 13.646343151040309, -2.6939274825329855],
        [-4.330127018922194, 13.250801893773982, -2.4999999999999996],
    ];
    let upper: &[[f64; 3]] = &[
        [-4.330127018922194, 13.250801893773984, 2.4999999999999996],
        [-4.339492309932418, 13.223521733037314, 2.479916068615986],
        [-4.339492309932419, 12.776478266962684, 2.4799160686159842],
        [-4.194337533786565, 12.353656848959691, 2.6939274825329846],
        [-3.9197577537986774, 12.000876740419232, 3.086068048014375],
        [-3.83022221559489, 11.942380253784101, 3.2139380484326963],
        [-3.5455079496746964, 11.75636714004904, 3.49865231435289],
        [-3.2139380484326967, 11.67240223763719, 3.83022221559489],
        [-3.1121438947755315, 11.646624457006604, 3.9014992493313145],
        [-2.6666273087855963, 11.68354101383273, 4.213453321238921],
        [-2.5000000000000004, 11.756630528031502, 4.330127018922193],
        [-2.2572368266990246, 11.863116328775915, 4.443329345750447],
        [-1.9283362595977307, 12.165890630063954, 4.5966981989613025],
        [-1.7155670873452515, 12.559053624124962, 4.695914093401933],
        [-1.6419861512090197, 13.000000000000002, 4.716714346726446],
        [-1.7155670873452524, 13.44094637587504, 4.695914093401933],
        [-1.9283362595977278, 13.834109369936042, 4.596698198961303],
        [-2.2572368266990273, 14.136883671224089, 4.4433293457504455],
        [-2.5000000000000004, 14.2433694719685, 4.330127018922193],
        [-2.6666273087855927, 14.31645898616727, 4.213453321238924],
        [-3.1121438947755315, 14.353375542993396, 3.9014992493313145],
        [-3.2139380484326967, 14.32759776236281, 3.83022221559489],
        [-3.545507949674708, 14.243632859950955, 3.4986523143528783],
        [-3.83022221559489, 14.0576197462159, 3.2139380484326963],
        [-3.919757753798679, 13.99912325958077, 3.0860680480143725],
        [-4.194337533786564, 13.646343151040313, 2.6939274825329864],
        [-4.330127018922194, 13.250801893773984, 2.4999999999999996],
    ];
    let mk = |pts: &[[f64; 3]], forward: bool| {
        let v: Vec<Vec3> = pts.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect();
        let (a, b) = (v[0], v[v.len() - 1]);
        Loop {
            coedges: vec![CoEdge {
                edge: Arc::new(Edge::new(Curve::Polyline(Arc::new(v)), a, b, true)),
                forward,
            }],
        }
    };
    let face = Face {
        surface: Surface::Cylinder {
            frame: Frame::new(
                Vec3::new(-3.0, 13.0, -10.479280648496852),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
            ),
            radius: 1.35801384879098,
        },
        same_sense: false,
        loops: vec![mk(lower, false), mk(upper, true)],
    };
    let m = try_tessellate_face(
        &face,
        &TessParams {
            deflection: 0.05,
            max_angle: 0.15,
            refine: true,
        },
    )
    .unwrap();
    let area: f64 = m
        .triangles
        .iter()
        .map(|t| {
            let [p, q, r] = t.map(|i| m.vertices[i as usize]);
            (q - p).cross(r - p).length() * 0.5
        })
        .sum();
    if std::env::var("TESSDBG").is_ok() {
        for t in &m.triangles {
            let [p, q, r] = t.map(|i| m.vertices[i as usize]);
            let ang = |v: Vec3| (v.y - 13.0).atan2(v.x + 3.0);
            eprintln!(
                "TRI a=({:.2},{:.2},{:.2}) z=({:.2},{:.2},{:.2}) area {:.3}",
                ang(p),
                ang(q),
                ang(r),
                p.z,
                q.z,
                r.z,
                (q - p).cross(r - p).length() * 0.5
            );
        }
    }
    assert!((area - 64.39).abs() < 0.05 * 64.39, "area {area}");
}

#[test]
fn an_offset_surface_is_the_exact_parallel_surface_of_its_base() {
    use crate::geom::{Frame, Surface};
    use std::sync::Arc;
    let base = Surface::Cylinder {
        frame: Frame::world(),
        radius: 3.0,
    };
    let off = Surface::Offset {
        base: Arc::new(base),
        d: 0.5,
    };
    let same = Surface::Cylinder {
        frame: Frame::world(),
        radius: 3.5,
    };
    for (u, v) in [(0.3, 1.0), (2.0, -4.0), (5.5, 0.0)] {
        assert!((off.point(u, v) - same.point(u, v)).length() < 1e-12);
        assert!((off.normal(u, v) - same.normal(u, v)).length() < 1e-12);
        let (iu, iv) = off.inverse(off.point(u, v), None);
        let du = (iu - u).rem_euclid(TAU);
        assert!(
            du.min(TAU - du) < 1e-9 && (iv - v).abs() < 1e-9,
            "{iu} {iv}"
        );
    }
    assert_eq!(off.period_u(), same.period_u());
}

#[test]
fn a_bspline_patch_extends_naturally_beyond_its_domain() {
    use crate::geom::Surface;
    use nurbix_nurbs::Vec3;
    // a bilinear patch over [0, 10] x [0, 10] in the z = 0 plane
    let pts = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(0.0, 10.0, 0.0),
        Vec3::new(10.0, 0.0, 0.0),
        Vec3::new(10.0, 10.0, 0.0),
    ];
    let patch = nurbix_nurbs::NurbsSurface::new(
        1,
        1,
        vec![0.0, 0.0, 1.0, 1.0],
        vec![0.0, 0.0, 1.0, 1.0],
        2,
        2,
        &pts,
        &[1.0; 4],
    )
    .unwrap();
    let s = Surface::nurbs(patch);
    // a point past the u = 1 side: the plain inverse stops at the border, the extended one
    // follows the continued surface
    let p = Vec3::new(11.0, 4.0, 0.5);
    let (u, _) = s.inverse(p, None);
    assert!((u - 1.0).abs() < 1e-9, "{u}");
    let (ue, ve) = s.inverse_extended(p, None);
    assert!(
        (ue - 1.1).abs() < 1e-9 && (ve - 0.4).abs() < 1e-9,
        "{ue} {ve}"
    );
    assert!((s.point(ue, ve) - Vec3::new(11.0, 4.0, 0.0)).length() < 1e-9);
}

#[test]
fn an_extrusion_continues_its_generator_beyond_its_domain() {
    use crate::geom::{Curve, Surface};
    use nurbix_nurbs::Vec3;
    use std::sync::Arc;
    // a quarter of a circle of radius 5 (interpolated), extruded along z
    let arc: Vec<Vec3> = (0..=8)
        .map(|i| {
            let a = std::f64::consts::FRAC_PI_2 * i as f64 / 8.0;
            Vec3::new(5.0 * a.cos(), 5.0 * a.sin(), 0.0)
        })
        .collect();
    let generator = nurbix_nurbs::fit::interpolate_curve(&arc, 3).unwrap();
    let (_, end) = generator.domain();
    let s = Surface::Extrusion {
        curve: Arc::new(Curve::Nurbs(Arc::new(generator))),
        dir: Vec3::new(0.0, 0.0, 1.0),
    };
    // a point a little past the quarter: the plain inverse stops at the generator's end, the
    // extended one follows the continued surface to the point's own foot
    let a = 100f64.to_radians();
    let p = Vec3::new(5.5 * a.cos(), 5.5 * a.sin(), 2.0);
    let (u, v) = s.inverse(p, None);
    assert!((u - end).abs() < 1e-9, "{u}");
    let (ue, ve) = s.inverse_extended(p, None);
    assert!(ue > end, "{ue}");
    let r = p - s.point(ue, ve);
    let n = s.normal(ue, ve);
    assert!(
        n.cross(r).length() < 1e-6 * n.length() * r.length(),
        "not square to the surface"
    );
    assert!(r.length() < (p - s.point(u, v)).length());
    assert!((r.length() - 0.5).abs() < 0.05, "{}", r.length());
}

#[test]
fn surface_parts_of_open_and_closed_patches() {
    use nurbix_nurbs::construct::skin;
    use nurbix_nurbs::primitives::make_arc;
    use nurbix_nurbs::Vec3;
    let (x, y) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0));
    // a closed tube (seam) from skinned circles, and an open bilinear patch
    let rings: Vec<_> = (0..3)
        .map(|k| {
            make_arc(
                Vec3::new(0.0, 0.0, k as f64),
                x,
                y,
                1.0,
                0.0,
                std::f64::consts::TAU,
            )
            .unwrap()
        })
        .collect();
    let tube = crate::primitives::surface_part(skin(&rings, 2).unwrap(), "tube");
    let (m, rep) = crate::tessellate_part(&tube, &crate::TessParams::for_part(&tube));
    assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
    let area = 2.0 * std::f64::consts::PI * 2.0;
    assert!(
        (m.surface_area() - area).abs() / area < 5e-3,
        "{}",
        m.surface_area()
    );
    let flat = nurbix_nurbs::NurbsSurface::new(
        1,
        1,
        vec![0.0, 0.0, 1.0, 1.0],
        vec![0.0, 0.0, 1.0, 1.0],
        2,
        2,
        &[
            Vec3::ZERO,
            Vec3::new(0.0, 2.0, 0.0),
            Vec3::new(3.0, 0.0, 0.0),
            Vec3::new(3.0, 2.0, 0.0),
        ],
        &[1.0; 4],
    )
    .unwrap();
    let patch = crate::primitives::surface_part(flat, "patch");
    assert_eq!(patch.faces[0].loops[0].coedges.len(), 4);
    let (m, _) = crate::tessellate_part(&patch, &crate::TessParams::for_part(&patch));
    assert!((m.surface_area() - 6.0).abs() < 1e-9);
}

#[test]
fn surface_second_derivatives_and_normal_curvature() {
    use crate::geom::{Curve, Frame, Surface};
    use nurbix_nurbs::Vec3;
    let f = Frame::new(
        Vec3::new(1.0, -2.0, 0.5),
        Vec3::new(0.3, 0.2, 1.0),
        Vec3::new(1.0, 0.0, 0.0),
    );
    let profile = nurbix_nurbs::fit::interpolate_curve(
        &[
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(2.5, 0.0, 1.0),
            Vec3::new(2.2, 0.0, 2.0),
            Vec3::new(3.0, 0.0, 3.0),
        ],
        3,
    )
    .unwrap();
    let wavy = nurbix_nurbs::fit::interpolate_surface(
        &(0..5)
            .flat_map(|i| (0..5).map(move |j| (i, j)))
            .map(|(i, j)| Vec3::new(i as f64, j as f64, ((i * j) as f64 * 0.7).sin()))
            .collect::<Vec<_>>(),
        5,
        5,
        3,
        3,
    )
    .unwrap();
    let surfaces = [
        Surface::Plane(f),
        Surface::Cylinder {
            frame: f,
            radius: 2.0,
        },
        Surface::Cone {
            frame: f,
            radius: 1.5,
            semi_angle: 0.4,
        },
        Surface::Sphere {
            frame: f,
            radius: 3.0,
        },
        Surface::Torus {
            frame: f,
            major: 4.0,
            minor: 1.0,
        },
        Surface::nurbs(wavy),
        Surface::Revolution {
            curve: std::sync::Arc::new(Curve::Nurbs(std::sync::Arc::new(profile.clone()))),
            origin: Vec3::new(0.0, 0.0, 0.0),
            axis: Vec3::new(0.0, 0.0, 1.0),
        },
        Surface::Screw {
            curve: std::sync::Arc::new(Curve::Nurbs(std::sync::Arc::new(profile.clone()))),
            origin: Vec3::new(0.0, 0.0, 0.0),
            axis: Vec3::new(0.0, 0.0, 1.0),
            pitch: 2.0,
        },
        Surface::Extrusion {
            curve: std::sync::Arc::new(Curve::Nurbs(std::sync::Arc::new(profile))),
            dir: Vec3::new(0.0, 1.0, 0.0),
        },
    ];
    let h = 1e-4;
    for (k, s) in surfaces.iter().enumerate() {
        for &(u, v) in &[(0.3, 0.4), (1.1, 0.7), (2.0, 0.2)] {
            let d = s.derivs2(u, v);
            let p = |a: f64, b: f64| s.point(a, b);
            let fd = [
                p(u, v),
                (p(u + h, v) - p(u - h, v)) * (0.5 / h),
                (p(u, v + h) - p(u, v - h)) * (0.5 / h),
                (p(u + h, v) + p(u - h, v) - p(u, v) * 2.0) * (1.0 / (h * h)),
                (p(u + h, v + h) - p(u + h, v - h) - p(u - h, v + h) + p(u - h, v - h))
                    * (0.25 / (h * h)),
                (p(u, v + h) + p(u, v - h) - p(u, v) * 2.0) * (1.0 / (h * h)),
            ];
            for i in 0..6 {
                let tol = if i < 3 { 1e-6 } else { 2e-3 };
                assert!(
                    (d[i] - fd[i]).length() < tol * (1.0 + fd[i].length()),
                    "surface {k}, derivative {i} at ({u}, {v}): {:?} vs {:?}",
                    d[i],
                    fd[i]
                );
            }
        }
    }
    // a sphere bends away from its outward normal by 1/R in every direction
    let sphere = &surfaces[3];
    for dir in [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.3, 1.0, -0.2)] {
        let k = sphere.normal_curvature(0.7, 0.3, dir);
        assert!((k + 1.0 / 3.0).abs() < 1e-9, "{k}");
    }
    // a cylinder: -1/r around, 0 along the axis
    let cyl = &surfaces[1];
    let [_, su, sv, ..] = cyl.derivs2(0.5, 0.5);
    assert!((cyl.normal_curvature(0.5, 0.5, su) + 0.5).abs() < 1e-9);
    assert!(cyl.normal_curvature(0.5, 0.5, sv).abs() < 1e-12);
}

/// The edge of `part` whose middle lies nearest `p`.
fn edge_near(part: &crate::Part, p: nurbix_nurbs::Vec3) -> std::sync::Arc<crate::topo::Edge> {
    part.edges()
        .into_iter()
        .min_by(|a, b| {
            let near = |e: &crate::topo::Edge| {
                e.polyline(1e-4)
                    .iter()
                    .map(|q| (*q - p).length())
                    .fold(f64::MAX, f64::min)
            };
            near(a).total_cmp(&near(b))
        })
        .unwrap()
}

fn wavy(off: nurbix_nurbs::Vec3, amp: f64) -> nurbix_nurbs::NurbsSurface {
    use nurbix_nurbs::Vec3;
    nurbix_nurbs::fit::interpolate_surface(
        &(0..6)
            .flat_map(|i| (0..6).map(move |j| (i, j)))
            .map(|(i, j)| {
                let (x, y) = (i as f64 * 2.0, j as f64 * 2.0);
                off + Vec3::new(x, y, amp * (0.4 * x).sin() * (0.3 * y + 0.5).cos())
            })
            .collect::<Vec<_>>(),
        6,
        6,
        3,
        3,
    )
    .unwrap()
}

#[test]
fn match_a_rational_band_to_a_sphere_g2() {
    use crate::continuity::{match_side, side_of, Continuity, FaceEdge};
    use nurbix_nurbs::primitives::make_arc;
    use nurbix_nurbs::Vec3;
    let sphere = crate::primitives::sphere_part(1.0);
    let equator = edge_near(&sphere, Vec3::new(0.0, 1.0, 0.0));
    let faces = FaceEdge::of(&sphere, &equator);
    assert_eq!(faces.len(), 2);
    // the northern hemisphere: leaving it across the equator goes down
    let north = faces
        .iter()
        .find(|f| f.sample(0.3, &mut None).out.z < -0.9)
        .expect("a face whose outside is below")
        .clone();
    let (x, y) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0));
    let rings: Vec<_> = [(0.0, 1.15), (-1.0, 1.3), (-2.0, 1.2)]
        .iter()
        .map(|&(z, r)| {
            make_arc(Vec3::new(0.0, 0.0, z), x, y, r, 0.0, std::f64::consts::TAU).unwrap()
        })
        .collect();
    let band = nurbix_nurbs::construct::skin(&rings, 2).unwrap();
    let band_part = crate::primitives::surface_part(band.clone(), "band");
    let top = edge_near(&band_part, Vec3::new(0.0, 1.15, 0.0));
    let side = side_of(&band, &top, 1e-9).unwrap();
    for cont in [0, 1, 2, 3].map(Continuity::of_order) {
        let (s, rep) = match_side(&band, side, &north, cont, true, 1e-7).unwrap();
        assert!(rep.within(cont, 1e-7), "{cont:?}: {rep:?}");
        // independently: on the equator, at the patch's side
        let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
        let v = if side == crate::continuity::Side::V0 {
            v0
        } else {
            v1
        };
        for i in 0..12 {
            let u = u0 + (u1 - u0) * (i as f64 + 0.37) / 12.0;
            let d = s.derivs_at(u, v, 2);
            let p = d[0][0];
            assert!((p.length() - 1.0).abs() < 1e-6 && p.z.abs() < 1e-6, "{p:?}");
            if cont != Continuity::G0 {
                let n = d[1][0].cross(d[0][1]);
                let radial = Vec3::new(p.x, p.y, 0.0);
                assert!(n.cross(radial).length() / (n.length() * radial.length()) < 1e-4);
            }
            if cont.order() >= 2 {
                let sv = d[0][1];
                let k = (p * (1.0 / p.length())).dot(d[0][2]) / sv.dot(sv);
                assert!((k + 1.0).abs() < 0.01, "normal curvature {k}");
            }
        }
        // the far ring did not move
        let far = if side == crate::continuity::Side::V0 {
            v1
        } else {
            v0
        };
        let q = s.point_at(0.5 * (u0 + u1), far);
        assert!((q.z + 2.0).abs() < 1e-9, "{q:?}");
    }
}

#[test]
fn match_and_blend_b_spline_patches() {
    use crate::continuity::{blend, match_side, side_of, BlendSide, Continuity, FaceEdge};
    use nurbix_nurbs::Vec3;
    let target = crate::primitives::surface_part(wavy(Vec3::ZERO, 1.0), "target");
    // the target's x = 10 side, and a patch beyond it with a gap
    let edge = edge_near(&target, Vec3::new(10.0, 5.0, 0.0));
    let face = FaceEdge::of(&target, &edge).pop().unwrap();
    assert!(face.sample(0.5, &mut None).out.x > 0.9);
    let patch = wavy(Vec3::new(12.0, 0.0, 0.5), -0.6);
    let patch_part = crate::primitives::surface_part(patch.clone(), "patch");
    let near = edge_near(&patch_part, Vec3::new(12.0, 5.0, 0.5));
    let side = side_of(&patch, &near, 1e-6).unwrap();
    let (m, rep) = match_side(&patch, side, &face, Continuity::G2, true, 1e-7).unwrap();
    assert!(rep.within(Continuity::G2, 1e-7), "{rep:?}");
    let (lo, _) = crate::primitives::surface_part(m, "m").bounds().unwrap();
    assert!(
        (lo.x - 0.0).abs() > 9.0,
        "the patch moved onto the target edge"
    );
    // blends from the target's x = 10 edge to the separate patch's x = 12 edge
    let other = FaceEdge::of(&patch_part, &near).pop().unwrap();
    for (ca, cb) in [
        (Continuity::G0, Continuity::G0),
        (Continuity::G1, Continuity::G1),
        (Continuity::G2, Continuity::G2),
        (Continuity::G2, Continuity::G1),
        (Continuity::G3, Continuity::G3),
        (Continuity::G1, Continuity::G3),
    ] {
        let (s, [ra, rb]) = blend(
            BlendSide {
                edge: &face,
                continuity: ca,
                tension: 1.0,
            },
            BlendSide {
                edge: &other,
                continuity: cb,
                tension: 1.0,
            },
            1e-6,
        )
        .unwrap();
        assert!(ra.gap < 1e-6 && rb.gap < 1e-6, "{ra:?} {rb:?}");
        if ca.order() >= 1 {
            assert!(ra.angle_deg < 0.05, "{ra:?}");
        }
        if cb.order() >= 1 {
            assert!(rb.angle_deg < 0.05, "{rb:?}");
        }
        if ca.order() >= 2 {
            assert!(ra.curvature < 0.02, "{ra:?}");
        }
        if cb.order() >= 2 {
            assert!(rb.curvature < 0.02, "{rb:?}");
        }
        assert_eq!(s.degrees().1, ca.order() + cb.order() + 1);
        // and as two bodies side by side are measured
        let made = crate::primitives::surface_part(s, "blend");
        for (cont, side) in [(ca, &face), (cb, &other)] {
            let at = side.sample(0.5, &mut None).p;
            let mine = FaceEdge::of(&made, &edge_near(&made, at)).pop().unwrap();
            let r = crate::continuity::join(side, &mine).unwrap().report;
            assert!(r.gap < 1e-6, "{r:?}");
            assert!(cont.order() < 1 || r.angle_deg < 0.05, "{r:?}");
            assert!(cont.order() < 2 || r.curvature < 0.02, "{r:?}");
            assert!(cont.order() < 3 || r.rate < 0.06, "{cont:?} {r:?}");
        }
    }
}

/// The change of the normal curvature along a surface, against curves whose curvature is known.
#[test]
fn the_third_order_of_a_surface_is_that_of_its_sections() {
    use crate::geom::{Curve, Frame, Surface};
    use nurbix_nurbs::Vec3;
    let v3 = Vec3::new;
    // any curve on the surface: its third derivative's normal part, by differences
    let check = |s: &Surface, u: f64, v: f64| {
        let way = |t: f64| s.point(u + 0.7 * t - 0.4 * t * t, v + 0.3 * t + 0.6 * t * t);
        let h = 2e-3;
        let p: Vec<Vec3> = (-3..=3).map(|k| way(k as f64 * h)).collect();
        let d1 = (p[4] - p[2]) * (0.75 / h) - (p[5] - p[1]) * (0.15 / h)
            + (p[6] - p[0]) * (1.0 / (60.0 * h));
        let d2 = ((p[4] + p[2]) * 1.5 - (p[5] + p[1]) * 0.15 + (p[6] + p[0]) * (1.0 / 90.0)
            - p[3] * (49.0 / 18.0))
            * (1.0 / (h * h));
        let d3 = ((p[5] - p[1]) - (p[4] - p[2]) * (13.0 / 8.0) - (p[6] - p[0]) * 0.125)
            * (1.0 / (h * h * h));
        let want = s.normal(u, v).dot(d3);
        let got = s.normal_third(u, v, d1, d2);
        let size = d3.length().max(1.0);
        assert!((want - got).abs() < 1e-4 * size, "{s:?}: {want} {got}");
    };
    let frame = Frame::new(v3(1.0, 2.0, 3.0), v3(0.2, 0.3, 1.0), v3(1.0, 0.0, 0.0));
    check(&Surface::Cylinder { frame, radius: 3.0 }, 0.4, 1.0);
    check(&Surface::Sphere { frame, radius: 3.0 }, 0.4, 0.5);
    let (radius, semi_angle) = (3.0, 0.4);
    check(
        &Surface::Cone {
            frame,
            radius,
            semi_angle,
        },
        0.4,
        1.0,
    );
    let (major, minor) = (5.0, 2.0);
    check(
        &Surface::Torus {
            frame,
            major,
            minor,
        },
        0.4,
        0.5,
    );
    let s = crate::primitives::surface_part(wavy(Vec3::ZERO, 1.0), "w");
    check(&s.faces[0].surface, 0.31, 0.43);
    let pts = [
        v3(2.0, 0.0, 0.0),
        v3(3.0, 0.5, 1.0),
        v3(2.5, 0.0, 2.0),
        v3(4.0, 0.0, 3.0),
    ];
    let curve = nurbix_nurbs::fit::interpolate_curve_at(&pts, &[0.0, 0.3, 0.6, 1.0], 3).unwrap();
    let curve = std::sync::Arc::new(Curve::Nurbs(curve.into()));
    let (origin, axis) = (Vec3::ZERO, v3(0.0, 0.0, 1.0));
    let turned = Surface::Revolution {
        curve: curve.clone(),
        origin,
        axis,
    };
    check(&turned, 0.4, 0.45);
    let dir = v3(0.0, 1.0, 0.2);
    check(&Surface::Extrusion { curve, dir }, 0.45, 0.4);
}

#[test]
fn joins_of_a_rounded_box_are_tangent_and_no_more() {
    use crate::continuity::{joins, Continuity};
    let b = crate::primitives::box_part(20.0, 20.0, 20.0);
    let edge = edge_near(&b, nurbix_nurbs::Vec3::new(20.0, 20.0, 10.0));
    let i = b
        .edges()
        .iter()
        .position(|e| std::sync::Arc::ptr_eq(e, &edge));
    let r = crate::fillet_edges(&b, &[i.unwrap()], 4.0).unwrap();
    let found = joins(&r, 10.0);
    assert_eq!(found.len(), 2, "both sides of the round");
    for (_, j) in &found {
        assert_eq!(j.report.reached(1e-6), Some(Continuity::G1), "{j:?}");
        // a plane against a round of 4: all of the curvature is missing
        assert!((j.report.curvature - 1.0).abs() < 1e-9);
    }
}

/// A wall whose rims lie off its cylinder by more than the deflection (a model's slack, as
/// boolean results carry): refinement measures the surface's own sag, not that gap, so it
/// does not keep splitting towards the rims.
#[test]
fn a_rim_off_its_surface_draws_no_refinement() {
    use crate::geom::{Curve, Frame, Surface};
    use crate::topo::{CoEdge, Edge, Face, Loop};
    use nurbix_nurbs::Vec3;
    use std::sync::Arc;
    let wall = |r: f64| {
        let ring = |z: f64, forward: bool| {
            let frame = Frame::new(
                Vec3::new(0.0, 0.0, z),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
            );
            let p = Vec3::new(r, 0.0, z);
            Loop {
                coedges: vec![CoEdge {
                    edge: Arc::new(Edge::new(Curve::Circle { frame, radius: r }, p, p, true)),
                    forward,
                }],
            }
        };
        Face {
            surface: Surface::Cylinder {
                frame: Frame::world(),
                radius: 10.0,
            },
            same_sense: true,
            loops: vec![ring(0.0, true), ring(10.0, false)],
        }
    };
    let params = TessParams {
        deflection: 0.005,
        max_angle: 0.15,
        refine: true,
    };
    let exact = try_tessellate_face(&wall(10.0), &params).unwrap();
    let area: f64 = exact
        .triangles
        .iter()
        .map(|t| {
            let [a, b, c] = t.map(|i| exact.vertices[i as usize]);
            0.5 * (b - a).cross(c - a).length()
        })
        .sum();
    assert!(
        (area - TAU * 10.0 * 10.0).abs() < 0.01 * TAU * 100.0,
        "{area}"
    );
    // rims 0.05 out: ten times the deflection
    let off = try_tessellate_face(&wall(10.05), &params).unwrap();
    assert!(
        off.triangles.len() <= exact.triangles.len() + exact.triangles.len() / 10,
        "{} triangles against {}",
        off.triangles.len(),
        exact.triangles.len()
    );
}

/// A cone split in two along a plane through its axis, each half bounded by its two generators
/// and half the rim, its loop starting at the apex (where `u` means nothing), and the rim's
/// disk: the halves meet the apex at half a turn each.
#[test]
fn halves_of_a_cone_meeting_at_the_apex_close_up() {
    use crate::geom::{Curve, Frame, Surface};
    use crate::topo::{CoEdge, Edge, Face, Loop, Part};
    use nurbix_nurbs::Vec3;
    use std::sync::Arc;
    let (h, a) = (10.0, 30f64.to_radians());
    let r = h * a.tan();
    let apex = Vec3::new(0.0, 0.0, 0.0);
    let (p1, p2) = (Vec3::new(r, 0.0, h), Vec3::new(-r, 0.0, h));
    let line = |a: Vec3, b: Vec3| Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true));
    let rim = Frame::new(
        Vec3::new(0.0, 0.0, h),
        Vec3::new(0.0, 0.0, 1.0),
        Vec3::new(1.0, 0.0, 0.0),
    );
    let arc = |a: Vec3, b: Vec3| {
        Arc::new(Edge::new(
            Curve::Circle {
                frame: rim,
                radius: r,
            },
            a,
            b,
            true,
        ))
    };
    let (g1, g2) = (line(apex, p1), line(apex, p2));
    let (front, back) = (arc(p1, p2), arc(p2, p1));
    let co = |e: &Arc<Edge>, forward: bool| CoEdge {
        edge: e.clone(),
        forward,
    };
    let cone = Surface::Cone {
        frame: Frame::world(),
        radius: 0.0,
        semi_angle: a,
    };
    let part = Part {
        name: "split cone".into(),
        faces: vec![
            Face {
                surface: cone.clone(),
                same_sense: true,
                loops: vec![Loop {
                    coedges: vec![co(&g1, true), co(&front, true), co(&g2, false)],
                }],
            },
            Face {
                surface: cone,
                same_sense: true,
                loops: vec![Loop {
                    coedges: vec![co(&g2, true), co(&back, true), co(&g1, false)],
                }],
            },
            Face {
                surface: Surface::Plane(rim),
                same_sense: true,
                loops: vec![Loop {
                    coedges: vec![co(&front, false), co(&back, false)],
                }],
            },
        ],
        ..Part::default()
    };
    let exact = std::f64::consts::PI * r * r * h / 3.0;
    for (params, within) in [
        (TessParams::for_part(&part), 3e-3),
        (
            TessParams {
                deflection: 1e-3,
                max_angle: 0.05,
                refine: true,
            },
            3e-4,
        ),
    ] {
        let (mut m, rep) = tessellate_part(&part, &params);
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        let v = m.signed_volume();
        m.weld(1e-9);
        assert!(m.is_watertight(), "the halves close up at the apex");
        // each half's image is the whole sector, not a fan of chords from the apex across it
        assert!((v - exact).abs() < within * exact, "{v} vs {exact}");
    }
}

#[test]
fn surfaces_across_their_axis_invert_and_face_as_their_parametrization() {
    // a double cone past its apex and a spindle torus across its axis (as STEP files give
    // countersunk heads and domes): points map back to themselves, normals are Su × Sv
    use crate::geom::{Frame, Surface};
    use nurbix_nurbs::Vec3;
    let frame = Frame::new(
        Vec3::new(1.0, -2.0, -12.5),
        Vec3::new(0.0, 0.0, -1.0),
        Vec3::new(-1.0, 0.0, 0.0),
    );
    let cone = Surface::Cone {
        frame,
        radius: 7.5,
        semi_angle: std::f64::consts::FRAC_PI_4,
    };
    let torus = Surface::Torus {
        frame,
        major: 8.25,
        minor: 54.87,
    };
    let cases = [
        (&cone, [(0.3, -14.0), (2.5, -17.0), (4.0, 3.0), (5.9, -1.0)]),
        (&torus, [(0.3, -1.9), (3.1, -1.8), (1.0, 0.4), (5.0, 2.1)]),
    ];
    for (s, uvs) in cases {
        for (u, v) in uvs {
            let p = s.point(u, v);
            let (iu, iv) = s.inverse(p, None);
            let q = s.point(iu, iv);
            assert!((q - p).length() < 1e-9, "{u},{v}: {p:?} came back as {q:?}");
            let h = 1e-6;
            let su = (s.point(iu + h, iv) - s.point(iu - h, iv)) / (2.0 * h);
            let sv = (s.point(iu, iv + h) - s.point(iu, iv - h)) / (2.0 * h);
            let n = su.cross(sv);
            let n = n / n.length();
            assert!(
                (s.normal(iu, iv) - n).length() < 1e-6,
                "{u},{v}: normal {:?} vs Su × Sv {n:?}",
                s.normal(iu, iv)
            );
        }
    }
}

#[test]
fn a_frustum_on_the_far_nappe_of_its_cone_closes_with_its_volume() {
    // radius 5 at z = 0 widening to 10 at z = 5, its side given past the apex of a cone whose
    // frame points down (radius -5 .. -10 there), as a countersunk head can come
    use crate::geom::{Curve, Frame, Surface};
    use crate::topo::{CoEdge, Edge, Face, Loop, Part};
    use nurbix_nurbs::Vec3;
    use std::sync::Arc;
    let world = Frame::world();
    let up = |z: f64| {
        Frame::new(
            Vec3::new(0.0, 0.0, z),
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(1.0, 0.0, 0.0),
        )
    };
    let circle = |z: f64, r: f64| {
        let start = Vec3::new(r, 0.0, z);
        Arc::new(Edge::new(
            Curve::Circle {
                frame: up(z),
                radius: r,
            },
            start,
            start,
            true,
        ))
    };
    let (bottom, top) = (circle(0.0, 5.0), circle(5.0, 10.0));
    let (a, b) = (Vec3::new(5.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 5.0));
    let seam = Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true));
    let co = |e: &Arc<Edge>, forward: bool| CoEdge {
        edge: e.clone(),
        forward,
    };
    let down = Frame {
        z: -world.z,
        y: -world.y,
        ..world
    };
    let part = Part {
        name: "frustum".into(),
        faces: vec![
            Face {
                surface: Surface::Cone {
                    frame: Frame::new(
                        Vec3::new(0.0, 0.0, -12.5),
                        Vec3::new(0.0, 0.0, -1.0),
                        Vec3::new(-1.0, 0.0, 0.0),
                    ),
                    radius: 7.5,
                    semi_angle: std::f64::consts::FRAC_PI_4,
                },
                same_sense: true,
                loops: vec![Loop {
                    coedges: vec![
                        co(&bottom, true),
                        co(&seam, true),
                        co(&top, false),
                        co(&seam, false),
                    ],
                }],
            },
            Face {
                surface: Surface::Plane(down),
                same_sense: true,
                loops: vec![Loop {
                    coedges: vec![co(&bottom, false)],
                }],
            },
            Face {
                surface: Surface::Plane(up(5.0)),
                same_sense: true,
                loops: vec![Loop {
                    coedges: vec![co(&top, true)],
                }],
            },
        ],
        ..Part::default()
    };
    let exact = std::f64::consts::PI * 5.0 / 3.0 * (100.0 + 50.0 + 25.0);
    let (mut m, rep) = tessellate_part(&part, &TessParams::for_part(&part));
    assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
    // the shading normals point out of the side, as its triangles do
    for t in &m.triangles {
        let [p, q, r] = t.map(|i| m.vertices[i as usize]);
        let n = (q - p).cross(r - p);
        for i in t {
            assert!(m.normals[*i as usize].dot(n) > 0.0);
        }
    }
    let v = m.signed_volume();
    m.weld(1e-9);
    assert!(m.is_watertight());
    assert!((v - exact).abs() < 3e-3 * exact, "{v} vs {exact}");
}

/// The coedges of `part` (face, coedge) that do not run with their face on their left seen
/// from outside, the B-Rep convention, judged by the face's own outward-facing triangles: the
/// border segment nearest the middle of a coedge runs the same way. Seams are run both ways.
fn coedges_against_their_faces(part: &crate::topo::Part) -> Vec<(usize, usize)> {
    use nurbix_nurbs::Vec3;
    use std::collections::HashMap;
    use std::sync::Arc;
    let p = TessParams::for_part(part);
    let mut bad = Vec::new();
    for (fi, f) in part.faces.iter().enumerate() {
        let m = tessellate_face(f, &p).expect("face tessellates");
        let mut uses: HashMap<(u32, u32), usize> = HashMap::new();
        for t in &m.triangles {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                *uses.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }
        let border: Vec<(Vec3, Vec3)> = m
            .triangles
            .iter()
            .flat_map(|t| (0..3).map(move |k| (t[k], t[(k + 1) % 3])))
            .filter(|(a, b)| uses[&((*a).min(*b), (*a).max(*b))] == 1)
            .map(|(a, b)| (m.vertices[a as usize], m.vertices[b as usize]))
            .collect();
        let coedges: Vec<_> = f.loops.iter().flat_map(|l| &l.coedges).collect();
        for (ci, c) in coedges.iter().enumerate() {
            if coedges
                .iter()
                .filter(|o| Arc::ptr_eq(&o.edge, &c.edge))
                .count()
                > 1
            {
                continue;
            }
            let mut pts = c.edge.polyline(p.deflection);
            if !c.forward {
                pts.reverse();
            }
            let k = (pts.len() / 2).max(1);
            let (p0, p1) = (pts[k - 1], pts[k]);
            let mid = (p0 + p1) * 0.5;
            let d = |e: &(Vec3, Vec3)| ((e.0 + e.1) * 0.5 - mid).length();
            let (a, b) = border.iter().min_by(|x, y| d(x).total_cmp(&d(y))).unwrap();
            if (*b - *a).dot(p1 - p0) <= 0.0 {
                bad.push((fi, ci));
            }
        }
    }
    bad
}

#[test]
fn built_solids_run_their_loops_with_the_face_on_the_left() {
    use crate::boolean::boolean;
    use crate::geom::Frame;
    use crate::profile::*;
    use crate::xform::Xform;
    use nurbix_mesh::csg::BoolOp;
    use nurbix_nurbs::Vec3;
    // a straight run into a quarter turn (the elbows are torus bands, the rings full circles)
    let path = [
        Seg2::Line {
            a: [-10.0, -8.0],
            b: [0.0, -8.0],
        },
        Seg2::Arc {
            center: [0.0, 0.0],
            r: 8.0,
            a0: -PI / 2.0,
            a1: 0.0,
        },
    ];
    let washer = Profile::circle([0.0, 0.0], 2.0).with_circular_hole([0.0, 0.0], 1.0);
    let ring = Profile::circle([6.0, 1.0], 2.0).with_circular_hole([6.0, 1.0], 1.0);
    let block = Profile {
        outer: Loop2 {
            segs: [[5.0, 0.0], [7.0, 0.0], [7.0, 1.0], [5.0, 1.0]]
                .iter()
                .zip([[7.0, 0.0], [7.0, 1.0], [5.0, 1.0], [5.0, 0.0]])
                .map(|(a, b)| Seg2::Line { a: *a, b })
                .collect(),
        },
        holes: vec![],
    };
    // a slot above the X axis: about X a profile turns the other way round
    let slot = Profile {
        outer: Loop2 {
            segs: Profile::slot(4.0, 2.0)
                .outer
                .segs
                .iter()
                .map(|s| match *s {
                    Seg2::Line { a, b } => Seg2::Line {
                        a: [a[0], a[1] + 6.0],
                        b: [b[0], b[1] + 6.0],
                    },
                    Seg2::Arc { center, r, a0, a1 } => Seg2::Arc {
                        center: [center[0], center[1] + 6.0],
                        r,
                        a0,
                        a1,
                    },
                })
                .collect(),
        },
        holes: vec![],
    };
    // a 3D polyline, a path turning two sharp corners and a closed square
    let coil_path: Vec<Vec3> = (0..=20)
        .map(|i| {
            let a = i as f64 / 20.0 * 1.5;
            Vec3::new(10.0 * a.cos(), 10.0 * a.sin(), 3.0 * a)
        })
        .collect();
    let corners = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(10.0, 0.0, 0.0),
        Vec3::new(10.0, 10.0, 0.0),
        Vec3::new(10.0, 10.0, 10.0),
    ];
    let square = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(20.0, 0.0, 0.0),
        Vec3::new(20.0, 20.0, 0.0),
        Vec3::new(0.0, 20.0, 0.0),
        Vec3::new(0.0, 0.0, 0.0),
    ];
    let cyl = cylinder_part(3.0, 5.0);
    let rim = cyl
        .edges()
        .iter()
        .position(|e| (e.start.z - 5.0).abs() < 1e-9 && (e.end.z - 5.0).abs() < 1e-9)
        .unwrap();
    let pin = cylinder_part(2.0, 4.0).transformed(&Xform::translation(Vec3::new(5.0, 5.0, -1.0)));
    let parts = [
        ("box", box_part(2.0, 3.0, 4.0)),
        ("cylinder", cylinder_part(2.0, 3.0)),
        ("cone", cone_part(2.0, 3.0)),
        ("sphere", sphere_part(2.0)),
        ("torus", torus_part(5.0, 1.0)),
        (
            "pipe",
            crate::pipe::pipe(&path, &Frame::world(), 1.5, 0.0).unwrap(),
        ),
        (
            "hollow pipe",
            crate::pipe::pipe(&path, &Frame::world(), 1.5, 0.5).unwrap(),
        ),
        (
            "swept washer",
            crate::sweep::sweep_local(&path, &washer).unwrap(),
        ),
        (
            "swept washer, twisted",
            crate::sweep::sweep_local_twisted(&path, &washer, 0.5, 1.0).unwrap(),
        ),
        (
            "ring revolved part way",
            revolve_local(&ring, ProfileAxis::Y, 1.5 * PI).unwrap(),
        ),
        (
            "ring revolved round",
            revolve_local(&ring, ProfileAxis::Y, TAU).unwrap(),
        ),
        (
            "washer swept along a 3D polyline",
            crate::sweep::sweep_polyline3(&coil_path, &washer, 0.5, 1.2).unwrap(),
        ),
        (
            "washer swept round mitred corners",
            crate::sweep::sweep_path3(&corners, &[1, 2], &washer, &Frame::world(), 0.0, 1.0)
                .unwrap(),
        ),
        (
            "block swept round a closed square",
            crate::sweep::sweep_path3(&square, &[0, 1, 2, 3], &block, &Frame::world(), 0.0, 1.0)
                .unwrap(),
        ),
        (
            "slot revolved about X",
            revolve_local(&slot, ProfileAxis::X, TAU).unwrap(),
        ),
        (
            "slot revolved part way about X",
            revolve_local(&slot, ProfileAxis::X, 2.0).unwrap(),
        ),
        (
            "coil",
            crate::helix::helix_sweep_local(&block, 3.0, 2.0).unwrap(),
        ),
        (
            "rounded rim",
            crate::fillet::fillet_edge(&cyl, rim, 0.5, false).unwrap(),
        ),
        (
            "plate less a pin",
            boolean(&box_part(10.0, 10.0, 2.0), &pin, BoolOp::Subtract).unwrap(),
        ),
    ];
    for (name, part) in &parts {
        let bad = coedges_against_their_faces(part);
        assert!(bad.is_empty(), "{name}: (face, coedge) {bad:?}");
    }
}

#[test]
fn ears_of_two_faces_lying_on_each_other_are_dropped() {
    use nurbix_mesh::TriMesh;
    use nurbix_nurbs::Vec3;
    // a tetrahedron whose edge AB is the curve between face 0 (ACB, ADC) and face 1 (ABD, BCD),
    // sampled at M a little off its chord; each face also took the points A, M, B as a triangle
    // (as two equal cylinders meeting at a mitre do): the two ears lie on each other, turned
    // opposite ways, and four triangles use the chord AB
    let (a, b, c, d) = (
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    );
    let m = Vec3::new(0.5, -1e-3, 0.0);
    let mut mesh = TriMesh::default();
    let mut tags = Vec::new();
    for (tri, tag) in [
        ([a, c, b], 0),
        ([a, d, c], 0),
        ([a, b, m], 0),
        ([a, b, d], 1),
        ([b, c, d], 1),
        ([a, m, b], 1),
    ] {
        let base = mesh.vertices.len() as u32;
        mesh.vertices.extend_from_slice(&tri);
        mesh.triangles.push([base, base + 1, base + 2]);
        tags.push(tag);
    }
    let closed = |mesh: &TriMesh| {
        let mut m = mesh.clone();
        m.weld(1e-9);
        m.is_watertight()
    };
    assert!(!closed(&mesh));
    let volume = mesh.signed_volume();
    crate::tess::drop_fins(&mut mesh, &mut tags, 1e-3);
    assert_eq!(mesh.triangles.len(), 4);
    assert_eq!(tags, vec![0, 0, 1, 1]);
    assert!(closed(&mesh));
    assert!((mesh.signed_volume() - volume).abs() < 1e-12);
    // a lone ear (the face across took the points apart) is kept: it is part of a face
    let mut lone = mesh.clone();
    let mut lone_tags = tags.clone();
    let base = lone.vertices.len() as u32;
    lone.vertices.extend_from_slice(&[a, b, m]);
    lone.triangles.push([base, base + 1, base + 2]);
    lone_tags.push(0);
    crate::tess::drop_fins(&mut lone, &mut lone_tags, 1e-3);
    assert_eq!(lone.triangles.len(), 5);
}

#[test]
fn a_round_far_wider_than_its_face_is_refused() {
    use crate::fillet::{fillet_edge, FilletError};
    use nurbix_nurbs::Vec3;
    // a plate 0.5 thick: its top rims take a round of 0.3, not one of 2 (the ball would reach
    // past the narrow side face, and a cutter carve through the plate)
    let plate = box_part(20.0, 20.0, 0.5);
    let rim = plate
        .edges()
        .iter()
        .position(|e| {
            let on = |p: Vec3| (p.z - 0.5).abs() < 1e-9 && p.y.abs() < 1e-9;
            on(e.start) && on(e.end)
        })
        .expect("top rim");
    let v0 = {
        let (m, _) = tessellate_part(&plate, &TessParams::for_part(&plate));
        m.signed_volume()
    };
    let small = fillet_edge(&plate, rim, 0.3, false).expect("fits");
    let (m, _) = tessellate_part(&small, &TessParams::for_part(&small));
    let removed = v0 - m.signed_volume();
    let want = (1.0 - PI / 4.0) * 0.3 * 0.3 * 20.0;
    assert!((removed - want).abs() < 0.05 * want, "{removed} vs {want}");
    assert_eq!(
        fillet_edge(&plate, rim, 2.0, false).unwrap_err(),
        FilletError::BadSize
    );
}

#[test]
fn a_full_turn_makes_discs_without_seams_and_shells_either_way_up() {
    use crate::profile::*;
    // a cup that widens upwards and one that narrows: the flat ends are plain discs (one
    // circle each), and both hollow out with the top open
    for (r0, r1) in [(30.0, 40.0), (40.0, 30.0)] {
        let pts = [[0.0, 0.0], [r0, 0.0], [r1, 60.0], [0.0, 60.0]];
        let segs = (0..4)
            .map(|i| Seg2::Line {
                a: pts[i],
                b: pts[(i + 1) % 4],
            })
            .collect();
        let profile = Profile {
            outer: Loop2 { segs },
            holes: vec![],
        };
        let solid = revolve_local(&profile, ProfileAxis::Y, TAU).unwrap();
        assert_eq!(solid.faces.len(), 3);
        for f in &solid.faces {
            if matches!(f.surface, crate::Surface::Plane(_)) {
                assert_eq!(f.loops.len(), 1);
                assert_eq!(f.loops[0].coedges.len(), 1);
            }
        }
        let top = solid
            .faces
            .iter()
            .position(|f| f.loops[0].coedges.iter().all(|c| c.edge.start.y == 60.0))
            .unwrap();
        let cup = crate::shell_body(&solid, 2.0, &[top]).expect("hollowed");
        let (mut m, rep) = tessellate_part(&cup, &TessParams::for_part(&cup));
        assert_eq!(rep.failed_faces, 0);
        m.weld(1e-7);
        assert!(m.is_watertight());
        // the frustum less the cavity: a frustum from the floor to the top, its radii the
        // wall's inner side
        let frustum = |a: f64, b: f64, h: f64| PI * h / 3.0 * (a * a + a * b + b * b);
        let slope = (r1 - r0) / 60.0;
        let inset = 2.0 * slope.hypot(1.0);
        let inner = |y: f64| r0 + slope * y - inset;
        let want = frustum(r0, r1, 60.0) - frustum(inner(2.0), inner(60.0), 58.0);
        let got = m.signed_volume();
        assert!((got - want).abs() < 0.01 * want, "{got} {want}");
    }
}

/// A twisted loft's sides are ruled between skew lines (hyperbolic paraboloids, degree 1
/// both ways): straight along both directions, yet curved. They were tessellated as two
/// triangles each whatever the deflection, so the solid lost a quarter of its volume on
/// screen, in STL and in the mesh boolean.
#[test]
fn twisted_ruled_faces_are_tessellated_to_the_deflection() {
    use crate::{tapered_extrude, Frame, Profile};
    let (twist, h) = (0.7f64, 10.0);
    let p = tapered_extrude(
        &Profile::rectangle(8.0, 6.0),
        &Frame::world(),
        h,
        1.0,
        twist,
    )
    .unwrap();
    // a section is the corners moved straight from the bottom to the turned top: the
    // rectangle under (1 - t) I + t R(twist), whose area is 48 det(...)
    let (c, s) = (twist.cos(), twist.sin());
    let exact = 48.0 * h * (1.0 - (1.0 - c) + (1.0 - c).powi(2) / 3.0 + s * s / 3.0);
    for d in [0.05, 0.005] {
        let (mut m, rep) = tessellate_part(
            &p,
            &TessParams {
                deflection: d,
                max_angle: 0.2,
                refine: false,
            },
        );
        m.weld(1e-7);
        assert_eq!(rep.failed_faces, 0);
        assert!(m.is_watertight());
        // two triangles over a cell miss it by at most the deflection: the volume within
        // the area of the sides times it
        let sides = 2.0 * (8.0 + 6.0) * h * 1.1;
        let v = m.signed_volume();
        assert!(
            (v - exact).abs() < sides * d,
            "deflection {d}: volume {v}, exactly {exact}"
        );
    }
}

/// Volumes of the boolean's results on refined triangles, every operation done exactly, and
/// union + intersection = A + B, difference + intersection = A.
fn exact_volumes_agree(a: &crate::Part, b: &crate::Part, what: &str) {
    use crate::exact::boolean_exact;
    use nurbix_mesh::csg::BoolOp;
    let vol = |p: &crate::Part| {
        let (lo, hi) = p.bounds().unwrap();
        let size = (hi - lo).length();
        let (mut m, rep) = tessellate_part(
            p,
            &TessParams {
                deflection: size * 2e-4,
                max_angle: 0.1,
                refine: true,
            },
        );
        m.weld(size * 1e-7);
        assert_eq!(rep.failed_faces, 0, "{what}");
        assert!(m.is_watertight(), "{what}: not closed");
        m.signed_volume()
    };
    let (va, vb) = (vol(a), vol(b));
    let r = |op| match boolean_exact(a, b, op) {
        Ok(p) => vol(&p),
        Err(e) => panic!("{what} {op:?}: not exact ({e:?})"),
    };
    let (u, s, i) = (r(BoolOp::Union), r(BoolOp::Subtract), r(BoolOp::Intersect));
    let tol = 2e-3 * (va + vb);
    assert!(
        (u + i - va - vb).abs() < tol,
        "{what}: union {u} + intersection {i} vs {va} + {vb}"
    );
    assert!(
        (s + i - va).abs() < tol,
        "{what}: difference {s} + intersection {i} vs {va}"
    );
}

fn centred(p: crate::Part) -> crate::Part {
    let (lo, hi) = p.bounds().unwrap();
    p.transformed(&crate::Xform::translation((lo + hi) * -0.5))
}

/// A coil's tube cut across by a box in several places: the tube face, closed round the
/// profile, keeps several bands, each between two rings round it. The pieces were told apart
/// by tessellating the face with all its rings, which took at most two rings round.
#[test]
fn a_tube_cut_in_several_places_keeps_its_bands() {
    use crate::{helix_sweep_local, Profile, Xform};
    use nurbix_nurbs::Vec3;
    let coil = centred(helix_sweep_local(&Profile::circle([4.0, 0.0], 1.0), 3.0, 2.5).unwrap());
    let (lo, hi) = coil.bounds().unwrap();
    let half = (hi - lo) * 0.5;
    let block = centred(box_part(5.0, 5.0, 5.0)).transformed(&Xform::translation(Vec3::new(
        half.x * 0.6,
        half.y * 0.2,
        half.z * 0.3,
    )));
    exact_volumes_agree(&coil, &block, "coil and box");
}

/// A box cutting a twisted sweep: the cuts are splines through traced points, which the fit
/// held only at the points. Where the tracer strode out the spline swung away between them
/// (a hook at an end, off the face), and the walk round the cut face took a wrong turn there.
#[test]
fn cuts_of_a_twisted_sweep_stay_on_the_surfaces() {
    use crate::{Profile, Seg2};
    let path = [
        Seg2::Line {
            a: [0.0, 0.0],
            b: [6.0, 0.0],
        },
        Seg2::Arc {
            center: [6.0, 5.0],
            r: 5.0,
            a0: -std::f64::consts::FRAC_PI_2,
            a1: 0.0,
        },
    ];
    let bent = centred(
        crate::sweep::sweep_local_twisted(&path, &Profile::rectangle(3.0, 2.0), 0.6, 0.8).unwrap(),
    );
    exact_volumes_agree(
        &bent,
        &centred(box_part(5.0, 5.0, 5.0)),
        "twisted sweep and box",
    );
}

/// Two equal cylinders at right angles (a tee of equal pipes) meet in two ellipses that cross
/// where the cylinders touch. The cuts crossed inside the faces with no vertex there, and the
/// walk round the cut faces could not tell the pieces' sides. Their common part is the
/// Steinmetz solid, 16 r³ / 3.
#[test]
fn equal_cylinders_at_right_angles_are_cut_exactly() {
    use crate::Frame;
    use nurbix_nurbs::Vec3;
    let (r, h) = (2.0, 12.0);
    let along = |axis: Vec3, x: Vec3, y: Vec3| {
        cylinder_part_in(
            Frame {
                o: axis * (-h / 2.0),
                x,
                y,
                z: axis,
            },
            r,
            h,
        )
    };
    let a = along(
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    );
    let b = along(
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
        Vec3::new(1.0, 0.0, 0.0),
    );
    exact_volumes_agree(&a, &b, "crossed cylinders");
    let common = crate::exact::boolean_exact(&a, &b, nurbix_mesh::csg::BoolOp::Intersect).unwrap();
    let (mut m, _) = tessellate_part(
        &common,
        &TessParams {
            deflection: 1e-3,
            max_angle: 0.05,
            refine: true,
        },
    );
    m.weld(1e-7);
    let want = 16.0 * r * r * r / 3.0;
    assert!(
        (m.signed_volume() - want).abs() < 2e-3 * want,
        "{} vs {want}",
        m.signed_volume()
    );
}

/// A cylinder standing inside a box against one of its walls touches the wall along a line.
/// The line cuts the cylinder's face into a ring walked there and back, which bounds nothing
/// and could not be laid out; the common part is the cylinder between the box's top and
/// bottom.
#[test]
fn a_cylinder_against_a_wall_is_clipped_exactly() {
    use crate::Xform;
    use nurbix_nurbs::Vec3;
    let (r, side) = (3.0, 10.0);
    let block = box_part(side, side, side);
    let post =
        cylinder_part(r, side + 4.0).transformed(&Xform::translation(Vec3::new(r, 5.0, -2.0)));
    let common = crate::exact::boolean_exact(&block, &post, nurbix_mesh::csg::BoolOp::Intersect)
        .expect("exact");
    let (mut m, rep) = tessellate_part(
        &common,
        &TessParams {
            deflection: 1e-3,
            max_angle: 0.05,
            refine: true,
        },
    );
    m.weld(1e-7);
    assert_eq!(rep.failed_faces, 0);
    assert!(m.is_watertight());
    let want = std::f64::consts::PI * r * r * side;
    assert!(
        (m.signed_volume() - want).abs() < 2e-3 * want,
        "{} vs {want}",
        m.signed_volume()
    );
}

/// A drill whose wall crosses a plate's face along a line that passes across the edge of a
/// small hole in it. The tracer strides out along a straight line, so no traced point fell in
/// the hole and the line was kept across it: a cut with nothing at its ends there.
#[test]
fn a_cut_passing_a_small_hole_is_clipped_there() {
    use crate::{Frame, Xform};
    use nurbix_mesh::csg::BoolOp;
    use nurbix_nurbs::Vec3;
    // a plate 12 x 0.2 x 12 with a hole of radius 0.3 across it at x = 3, z = 6
    let plate =
        box_part(12.0, 0.2, 12.0).transformed(&Xform::translation(Vec3::new(-6.0, 0.0, 0.0)));
    let across = Frame {
        o: Vec3::new(3.0, -1.0, 6.0),
        x: Vec3::new(1.0, 0.0, 0.0),
        y: Vec3::new(0.0, 0.0, -1.0),
        z: Vec3::new(0.0, 1.0, 0.0),
    };
    let holed = crate::exact::boolean_exact(
        &plate,
        &cylinder_part_in(across, 0.3, 2.0),
        BoolOp::Subtract,
    )
    .expect("hole");
    // a drill along z whose wall meets the face y = 0 at x = 2.75 (through the hole's edge)
    let r = 2.75f64.hypot(0.1);
    let drill = cylinder_part(r, 14.0).transformed(&Xform::translation(Vec3::new(0.0, 0.1, -1.0)));
    exact_volumes_agree(&holed, &drill, "drill past a hole");
}

/// A ball cut out of a twisted block leaves the ball's pieces each with one ring round its
/// pole, and a ring that turns back on itself in the sphere's parameters. Its seam to the pole
/// was laid from the ring's first point and crossed the ring elsewhere: the face was cut there
/// at a vertex its neighbour did not have, and the result did not close.
#[test]
fn a_ball_out_of_a_twisted_block_closes() {
    use crate::{tapered_extrude, Frame, Profile};
    let block = centred(
        tapered_extrude(
            &Profile::rectangle(8.0, 6.0),
            &Frame::world(),
            10.0,
            0.6,
            0.7,
        )
        .unwrap(),
    );
    exact_volumes_agree(&block, &sphere_part(3.5), "ball in a twisted block");
}

fn volume_fine(p: &crate::Part) -> f64 {
    let (mut m, rep) = tessellate_part(
        p,
        &TessParams {
            deflection: 1e-3,
            max_angle: 0.05,
            refine: true,
        },
    );
    assert_eq!(rep.failed_faces, 0);
    m.weld(1e-7);
    assert!(m.is_watertight());
    m.signed_volume()
}

/// A box's top face's four edges rounded together: at each corner (its upright edge sharp) the
/// two rounds meet in a mitre, taking what both take. Rounded one after another, the second
/// stopped where the first round begins and left a lip over it.
#[test]
fn rounds_of_a_face_s_edges_meet_in_mitres() {
    use std::f64::consts::PI;
    let (a, b, c, r) = (10.0f64, 8.0f64, 6.0f64, 1.5f64);
    let p = box_part(a, b, c);
    let edges = p.edges();
    let top: Vec<usize> = (0..edges.len())
        .filter(|&k| (edges[k].start.z - c).abs() < 1e-9 && (edges[k].end.z - c).abs() < 1e-9)
        .collect();
    let out = crate::fillet_edges(&p, &top, r).unwrap();
    // what both rounds take in a corner cube [0, r]^3, by a fine sum
    let n = 800;
    let mut both = 0.0;
    for i in 0..n {
        for k in 0..n {
            let (x, z) = (
                (i as f64 + 0.5) / n as f64 * r,
                (k as f64 + 0.5) / n as f64 * r,
            );
            if (r - x).hypot(r - z) > r {
                both += r - (r * r - (r - z) * (r - z)).max(0.0).sqrt();
            }
        }
    }
    both *= (r / n as f64).powi(2);
    let want = a * b * c - (1.0 - PI / 4.0) * r * r * (2.0 * a + 2.0 * b) + 4.0 * both;
    let got = volume_fine(&out);
    assert!((got - want).abs() < 1e-3 * want, "{got} vs {want}");
}

/// Every edge of a slot picked: the seams where its sides run into its round ends are smooth
/// and left out, the rims rounded as chains, the result the inner slot grown by a ball.
#[test]
fn picking_every_edge_of_a_slot_rounds_its_rims() {
    use crate::{extrude, Frame, Profile};
    use std::f64::consts::PI;
    let slot = extrude(&Profile::slot(8.0, 4.0), &Frame::world(), 3.0).unwrap();
    let all: Vec<usize> = (0..slot.edges().len()).collect();
    let r = 0.5;
    let out = crate::fillet_edges(&slot, &all, r).unwrap();
    let (rho, h) = (2.0 - r, 3.0 - 2.0 * r);
    let (area, perim) = (8.0 * rho + PI * rho * rho, 8.0 + 2.0 * PI * rho);
    let want = area * h
        + r * (2.0 * area + perim * h)
        + r * r * (PI * h + PI * perim / 2.0)
        + 4.0 / 3.0 * PI * r.powi(3);
    let got = volume_fine(&out);
    assert!((got - want).abs() < 1e-3 * want, "{got} vs {want}");
}

/// A square pyramid's eight edges rounded: four meet at the apex. And a tapered extrusion
/// (its sides flat B-spline faces, made planes for the rounding) with every edge rounded.
#[test]
fn a_pyramid_and_a_frustum_round_at_every_corner() {
    use crate::{tapered_extrude, Frame, Profile};
    use nurbix_nurbs::Vec3;
    let apex = Vec3::new(3.0, 3.0, 5.0);
    let pts = [
        Vec3::ZERO,
        Vec3::new(6.0, 0.0, 0.0),
        Vec3::new(6.0, 6.0, 0.0),
        Vec3::new(0.0, 6.0, 0.0),
        apex,
    ];
    let pyramid = crate::hull::hull_part(&pts, "pyramid").unwrap();
    let all: Vec<usize> = (0..pyramid.edges().len()).collect();
    let rounded = crate::fillet_edges(&pyramid, &all, 0.4).unwrap();
    let (before, after) = (volume_fine(&pyramid), volume_fine(&rounded));
    assert!(
        after < before && before - after < 3.0,
        "{before} -> {after}"
    );
    let frustum = tapered_extrude(
        &Profile::rectangle(8.0, 6.0),
        &Frame::world(),
        5.0,
        0.5,
        0.0,
    )
    .unwrap();
    let all: Vec<usize> = (0..frustum.edges().len()).collect();
    let rounded = crate::fillet_edges(&frustum, &all, 0.6).unwrap();
    let (before, after) = (volume_fine(&frustum), volume_fine(&rounded));
    assert!(
        after < before && before - after < 10.0,
        "{before} -> {after}"
    );
}

/// A box's top face's edges rounded one at a time, as the program's history does: each later
/// edge, cut short by the round before, is carried on past its end to meet that round in a
/// mitre (it used to stop where the round begins and leave a lip over it, 0.4 a corner here).
#[test]
fn rounds_made_one_after_another_meet_in_mitres() {
    use std::f64::consts::PI;
    let (a, b, c, r) = (10.0f64, 8.0f64, 6.0f64, 1.5f64);
    let mut p = box_part(a, b, c);
    for _ in 0..4 {
        let edges = p.edges();
        let k = (0..edges.len())
            .find(|&k| {
                let e = &edges[k];
                let m = (e.start + e.end) * 0.5;
                (e.start.z - c).abs() < 1e-9
                    && (e.end.z - c).abs() < 1e-9
                    && matches!(e.curve, crate::Curve::Line { .. })
                    && (m.x.abs() < 1e-9
                        || (m.x - a).abs() < 1e-9
                        || m.y.abs() < 1e-9
                        || (m.y - b).abs() < 1e-9)
            })
            .unwrap();
        p = crate::fillet_edge(&p, k, r, false).unwrap();
    }
    let n = 800;
    let mut both = 0.0;
    for i in 0..n {
        for k in 0..n {
            let (x, z) = (
                (i as f64 + 0.5) / n as f64 * r,
                (k as f64 + 0.5) / n as f64 * r,
            );
            if (r - x).hypot(r - z) > r {
                both += r - (r * r - (r - z) * (r - z)).max(0.0).sqrt();
            }
        }
    }
    both *= (r / n as f64).powi(2);
    let want = a * b * c - (1.0 - PI / 4.0) * r * r * (2.0 * a + 2.0 * b) + 4.0 * both;
    let got = volume_fine(&p);
    // (the cutter's end, shaped for a flat end face, takes a little more along the mitre)
    assert!((got - want).abs() < 1e-3 * want, "{got} vs {want}");
}

/// A box across a cylinder's bottom rim, near where the rim is furthest along -y. The face's
/// parameter range was the box of a coarse outline, short of the circle by the sagitta of its
/// chords between corners: the cut along the bottom face stopped there, its end not on the
/// rim, and the boolean fell to the mesh.
#[test]
fn a_cut_across_a_cylinders_rim_reaches_the_rim() {
    use crate::Frame;
    use nurbix_nurbs::Vec3;
    // (a box of a chain of the sweep, its corner inside the cylinder near the rim)
    let post = centred(cylinder_part(8.0, 16.0));
    let (x, y, z) = (
        Vec3::new(
            3.8782719757475106,
            -0.13031542657130135,
            -1.8376325556767448,
        ),
        Vec3::new(0.0, -6.26317102411315, 0.44415179801586824),
        Vec3::new(
            -1.7966963019009654,
            -0.26755486770015935,
            -3.772903548349923,
        ),
    );
    let at = Frame {
        o: Vec3::new(-0.5697983643402971, -7.32807914334362, -7.645168121076551),
        x: x * (1.0 / x.length()),
        y: y * (1.0 / y.length()),
        z: z * (1.0 / z.length()),
    };
    let block = box_part(x.length(), y.length(), z.length())
        .transformed(&crate::Xform::from_frames(&Frame::world(), &at));
    exact_volumes_agree(&post, &block, "block across a cylinder's rim");
}
