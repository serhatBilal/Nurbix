use crate::io::*;
use crate::tessellate::tessellate_surface;
use crate::TriMesh;
use nurbix_nurbs::primitives::{make_arc, make_revolved_surface};
use nurbix_nurbs::Vec3;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

fn sphere(n: usize) -> TriMesh {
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
    tessellate_surface(&s, 2 * n, n)
}

#[test]
fn sphere_tessellation_area_volume() {
    let m = sphere(48);
    assert!((m.surface_area() - 4.0 * PI).abs() / (4.0 * PI) < 0.01);
    assert!((m.signed_volume().abs() - 4.0 / 3.0 * PI).abs() / (4.0 / 3.0 * PI) < 0.01);
    assert!(m.normals.iter().all(|n| (n.length() - 1.0).abs() < 1e-9));
}

#[test]
fn weld_makes_sphere_watertight() {
    let mut m = sphere(16);
    assert!(!m.is_watertight()); // seam + poles duplicated
    m.weld(1e-9);
    assert!(m.is_watertight());
    let (lo, hi) = m.bounds().unwrap();
    assert!((hi.x - 1.0).abs() < 1e-9 && (lo.z + 1.0).abs() < 1e-9);
}

#[test]
fn stl_binary_roundtrip() {
    let mut m = sphere(8);
    m.weld(1e-9);
    let back = read_stl(&write_stl_binary(&m)).unwrap();
    assert_eq!(back.triangles.len(), m.triangles.len());
    assert!((back.signed_volume() - m.signed_volume()).abs() < 1e-4);
    assert!(back.is_watertight());
}

#[test]
fn stl_ascii_roundtrip() {
    let mut m = sphere(6);
    m.weld(1e-9);
    let txt = write_stl_ascii(&m, "ball");
    let back = read_stl(txt.as_bytes()).unwrap();
    assert_eq!(back.triangles.len(), m.triangles.len());
    assert!((back.signed_volume() - m.signed_volume()).abs() < 1e-9);
}

#[test]
fn obj_roundtrip_and_errors() {
    let mut m = sphere(6);
    m.weld(1e-9);
    m.compute_normals();
    let back = read_obj(&write_obj(&m)).unwrap();
    assert_eq!(back.triangles, m.triangles);
    assert_eq!(back.normals.len(), m.vertices.len());
    assert!(read_obj("v 1 2\n").is_err());
    assert!(read_obj("v 0 0 0\nf 1 2 3\n").is_err());
    assert!(read_stl(b"garbage").is_err());
}

#[test]
fn primitive_volumes_and_orientation() {
    use crate::shapes::*;
    let rel = |a: f64, b: f64| (a - b).abs() / b;
    let (r, h) = (1.5, 4.0);
    let cyl = cylinder(r, h, 96);
    assert!(
        rel(cyl.signed_volume(), PI * r * r * h) < 2e-3,
        "cylinder {}",
        cyl.signed_volume()
    );
    let con = cone(r, h, 96);
    assert!(
        rel(con.signed_volume(), PI * r * r * h / 3.0) < 2e-3,
        "cone {}",
        con.signed_volume()
    );
    let tor = torus(3.0, 0.75, 64);
    assert!(
        rel(tor.signed_volume(), 2.0 * PI * PI * 3.0 * 0.75 * 0.75) < 5e-3,
        "torus {}",
        tor.signed_volume()
    );
    let sph = sphere(2.0, 48);
    assert!(
        rel(sph.signed_volume(), 4.0 / 3.0 * PI * 8.0) < 5e-3,
        "sphere {}",
        sph.signed_volume()
    );
    let b = cuboid(2.0, 3.0, 4.0);
    assert!(rel(b.signed_volume(), 24.0) < 1e-12);
    assert!(rel(b.surface_area(), 52.0) < 1e-12);
    let mut b = b;
    b.weld(1e-9);
    assert!(b.is_watertight());
    // all patch normals point away from the solid's interior
    for m in [&cyl, &con, &tor, &sph] {
        assert!(m.signed_volume() > 0.0);
    }
}

#[test]
fn feature_edges_of_primitives() {
    use crate::shapes::*;
    // A cube has exactly its 12 real edges (face diagonals are coplanar).
    assert_eq!(cuboid(1.0, 2.0, 3.0).feature_edges(30.0, 1e-9).len(), 12);
    // A smooth sphere has none.
    assert_eq!(sphere(1.0, 24).feature_edges(30.0, 1e-7).len(), 0);
    // Cylinder: the two cap circles only (96 segments each).
    assert_eq!(
        cylinder(1.0, 2.0, 96).feature_edges(30.0, 1e-7).len(),
        2 * 96
    );
}

fn moved(mut m: TriMesh, d: Vec3) -> TriMesh {
    for v in &mut m.vertices {
        *v += d;
    }
    m
}

#[test]
fn csg_cube_operations_have_exact_volumes() {
    use crate::csg::{boolean, BoolOp};
    use crate::shapes::cuboid;
    let a = cuboid(2.0, 2.0, 2.0);
    let b = moved(cuboid(2.0, 2.0, 2.0), Vec3::new(1.0, 1.0, 1.0)); // overlaps in a 1×1×1 cube
    let vol = |op| boolean(&a, &b, op).signed_volume();
    assert!(
        (vol(BoolOp::Union) - 15.0).abs() < 1e-9,
        "union {}",
        vol(BoolOp::Union)
    );
    assert!((vol(BoolOp::Subtract) - 7.0).abs() < 1e-9);
    assert!((vol(BoolOp::Intersect) - 1.0).abs() < 1e-9);
    // disjoint operands
    let far = moved(cuboid(1.0, 1.0, 1.0), Vec3::new(10.0, 0.0, 0.0));
    assert!((boolean(&a, &far, BoolOp::Union).signed_volume() - 9.0).abs() < 1e-9);
    assert!(boolean(&a, &far, BoolOp::Intersect).triangles.is_empty());
    assert!((boolean(&a, &far, BoolOp::Subtract).signed_volume() - 8.0).abs() < 1e-9);
}

#[test]
fn csg_within_a_budget_gives_up_or_matches_the_unbounded_result() {
    use crate::csg::{boolean_tagged, boolean_tagged_within, BoolOp};
    use crate::shapes::{cuboid, sphere};
    // a convex ball: every triangle lies in front of every other's plane, so its tree is a
    // chain as long as the mesh (the case that once held the square of its size)
    let ball = moved(sphere(1.5, 48), Vec3::new(1.0, 1.0, 1.0));
    let cube = cuboid(2.0, 2.0, 2.0);
    let (full, tags) = boolean_tagged(&ball, &[], &cube, &[], BoolOp::Subtract);
    let (within, within_tags) =
        boolean_tagged_within(&ball, &[], &cube, &[], BoolOp::Subtract, u64::MAX / 2)
            .expect("no real limit");
    assert_eq!(full.triangles.len(), within.triangles.len());
    assert_eq!(tags, within_tags);
    assert!((full.signed_volume() - within.signed_volume()).abs() < 1e-12);
    // far too little to classify the ball's triangles even once: given up
    assert!(boolean_tagged_within(&ball, &[], &cube, &[], BoolOp::Subtract, 1000).is_none());
}

#[test]
fn csg_curved_bodies_match_analytic_volumes() {
    use crate::csg::{boolean, BoolOp};
    use crate::shapes::{cuboid, cylinder, sphere};
    // plate with a through hole
    let plate = cuboid(10.0, 10.0, 2.0);
    let pin = moved(cylinder(2.0, 4.0, 64), Vec3::new(5.0, 5.0, -1.0));
    let holed = boolean(&plate, &pin, BoolOp::Subtract);
    let exact = 200.0 - PI * 4.0 * 2.0;
    assert!(
        (holed.signed_volume() - exact).abs() / exact < 5e-3,
        "{} vs {exact}",
        holed.signed_volume()
    );
    // sphere ∩ cube: cube [0,2]^3 around the sphere's centre octant
    let ball = moved(sphere(1.5, 32), Vec3::new(1.0, 1.0, 1.0));
    let lens = boolean(&ball, &cuboid(2.0, 2.0, 2.0), BoolOp::Intersect);
    let (u, i) = (
        boolean(&ball, &cuboid(2.0, 2.0, 2.0), BoolOp::Union).signed_volume(),
        lens.signed_volume(),
    );
    let (vb, vc) = (ball.signed_volume(), 8.0);
    assert!(
        (u + i - vb - vc).abs() / (vb + vc) < 1e-6,
        "inclusion–exclusion: {u} + {i} vs {}",
        vb + vc
    );
    // normals stay unit length after interpolation
    assert!(holed
        .normals
        .iter()
        .all(|n| (n.length() - 1.0).abs() < 1e-9));
}

#[test]
fn centroid_and_mirror() {
    use crate::shapes::cuboid;
    let m = moved(cuboid(2.0, 4.0, 6.0), Vec3::new(10.0, 0.0, 0.0));
    let c = m.centroid().unwrap();
    assert!((c - Vec3::new(11.0, 2.0, 3.0)).length() < 1e-9, "{c:?}");
    let mir = m.mirrored(Vec3::new(1.0, 0.0, 0.0));
    assert!(
        (mir.signed_volume() - m.signed_volume()).abs() < 1e-9,
        "volume keeps its sign"
    );
    assert!((mir.centroid().unwrap() - Vec3::new(-11.0, 2.0, 3.0)).length() < 1e-9);
}

#[test]
fn principal_moments_of_a_box_and_a_shifted_box() {
    use crate::shapes::cuboid;
    // box a x b x c, mass abc: I = m (b² + c²) / 12 about the axis along a
    let (a, b, c) = (2.0, 4.0, 6.0);
    let m = a * b * c;
    let mut want = [
        m * (b * b + c * c) / 12.0,
        m * (a * a + c * c) / 12.0,
        m * (a * a + b * b) / 12.0,
    ];
    want.sort_by(f64::total_cmp);
    let got = cuboid(a, b, c).principal_moments().unwrap();
    for i in 0..3 {
        assert!(
            (got[i] - want[i]).abs() < 1e-9 * want[2],
            "{got:?} {want:?}"
        );
    }
    // a tilted box has off-diagonal terms; the principal moments stay
    let mut tilted = cuboid(a, b, c);
    for v in &mut tilted.vertices {
        let (s, co) = (0.5f64, 0.75f64.sqrt());
        let (x, y, z) = (v.x, v.y, v.z);
        *v = Vec3::new(co * x - s * y, s * x + co * y, z);
        *v = Vec3::new(v.x, co * v.y - s * v.z, s * v.y + co * v.z);
    }
    let got = tilted.principal_moments().unwrap();
    for i in 0..3 {
        assert!(
            (got[i] - want[i]).abs() < 1e-9 * want[2],
            "{got:?} {want:?}"
        );
    }
    // the full tensor is symmetric and its trace is the sum of the principal moments
    let t = tilted.inertia_tensor().unwrap();
    assert!((t[0][1] - t[1][0]).abs() < 1e-9 * want[2]);
    assert!((t[0][2] - t[2][0]).abs() < 1e-9 * want[2]);
    assert!((t[1][2] - t[2][1]).abs() < 1e-9 * want[2]);
    assert!((t[0][0] + t[1][1] + t[2][2] - want.iter().sum::<f64>()).abs() < 1e-9 * want[2]);
    assert!(t[0][1].abs() > 1e-3, "a tilted box has products of inertia");
    // moments are about the centre of mass: moving the box changes nothing
    let far = moved(cuboid(a, b, c), Vec3::new(50.0, -20.0, 7.0));
    let got = far.principal_moments().unwrap();
    for i in 0..3 {
        assert!(
            (got[i] - want[i]).abs() < 1e-6 * want[2],
            "{got:?} {want:?}"
        );
    }
}

#[test]
fn section_area_of_a_box_and_of_a_hollow_box() {
    use crate::shapes::cuboid;
    let id = |v: Vec3| v;
    let b = moved(cuboid(2.0, 4.0, 6.0), Vec3::new(1.0, 0.0, 0.0));
    // cut across z: 2 x 4; across x: 4 x 6; the plane may sit at a vertex height too
    let z = b.section_area(Vec3::new(0.0, 0.0, 1.0), 2.5, id);
    assert!((z - 8.0).abs() < 1e-9, "{z}");
    let x = b.section_area(Vec3::new(1.0, 0.0, 0.0), 2.0, id);
    assert!((x - 24.0).abs() < 1e-9, "{x}");
    assert!(b.section_area(Vec3::new(1.0, 0.0, 0.0), 50.0, id) < 1e-12);
    // a plane exactly at a vertex layer still gives a clean area
    let at = b.section_area(Vec3::new(0.0, 0.0, 1.0), 0.0, id);
    assert!((at - 8.0).abs() < 1e-9 || at < 1e-9, "{at}");
    // a hole counts negative: outer box minus an inner reversed box
    let mut hollow = cuboid(10.0, 10.0, 10.0);
    let mut inner = moved(cuboid(4.0, 4.0, 4.0), Vec3::new(3.0, 3.0, 3.0));
    inner.flip();
    hollow.append(&inner);
    let h = hollow.section_area(Vec3::new(0.0, 0.0, 1.0), 5.0, id);
    assert!((h - 84.0).abs() < 1e-9, "{h}");
}

#[test]
fn section_loops_chain_into_closed_outlines() {
    use crate::shapes::cuboid;
    let id = |v: Vec3| v;
    let n = Vec3::new(0.0, 0.0, 1.0);
    let mut hollow = cuboid(10.0, 10.0, 10.0);
    let mut inner = moved(cuboid(4.0, 4.0, 4.0), Vec3::new(3.0, 3.0, 3.0));
    inner.flip();
    hollow.append(&inner);
    let loops = hollow.section_loops(n, 5.0, id);
    assert_eq!(loops.len(), 2, "outer outline and the hole");
    for l in &loops {
        assert!((l[0] - l[l.len() - 1]).length() < 1e-9, "closed");
    }
    let shoelace = |l: &Vec<Vec3>| {
        l.windows(2)
            .map(|w| w[0].x * w[1].y - w[1].x * w[0].y)
            .sum::<f64>()
            / 2.0
    };
    let total: f64 = loops.iter().map(shoelace).sum();
    assert!((total.abs() - 84.0).abs() < 1e-9, "{total}");
}

#[test]
fn vertex_curvature_of_a_sphere_and_a_cylinder() {
    let r = 2.0;
    let sphere = crate::shapes::sphere(r, 48);
    let c = sphere.vertex_curvature();
    let mut checked = 0;
    for (&(k, h), v) in c.iter().zip(&sphere.vertices) {
        // the poles of a UV sphere have many thin triangles: look at the middle latitudes
        if k.is_nan() || v.z.abs() > 0.8 * r {
            continue;
        }
        assert!((k - 1.0 / (r * r)).abs() < 0.03, "K {k}");
        assert!((h - 1.0 / r).abs() < 0.03, "H {h}");
        checked += 1;
    }
    assert!(checked > 100);
    // torus R = 3, r = 1: the outer equator is convex, the inner one saddle-shaped
    let torus = crate::shapes::torus(3.0, 1.0, 96);
    let c = torus.vertex_curvature();
    let (mut outer, mut inner) = (0, 0);
    for (&(k, h), v) in c.iter().zip(&torus.vertices) {
        if k.is_nan() || v.z.abs() > 1e-6 {
            continue;
        }
        let rho = (v.x * v.x + v.y * v.y).sqrt();
        if (rho - 4.0).abs() < 1e-6 {
            assert!(
                (k - 0.25).abs() < 0.02 && (h - 0.625).abs() < 0.02,
                "{k} {h}"
            );
            outer += 1;
        } else if (rho - 2.0).abs() < 1e-6 {
            assert!((k + 0.5).abs() < 0.03 && (h - 0.25).abs() < 0.03, "{k} {h}");
            inner += 1;
        }
    }
    assert!(outer > 10 && inner > 10, "{outer} {inner}");
}

#[test]
fn decimation_keeps_a_sphere_closed_and_round() {
    let mut m = sphere(64);
    m.weld(1e-9);
    assert!(m.is_watertight());
    let lean = m.decimate(0.01);
    assert!(
        lean.triangles.len() * 3 < m.triangles.len(),
        "{} of {}",
        lean.triangles.len(),
        m.triangles.len()
    );
    let mut check = lean.clone();
    check.weld(1e-9);
    assert!(check.is_watertight(), "closed and manifold");
    // every vertex stays near the unit sphere, the volume near the original
    assert!(lean
        .vertices
        .iter()
        .all(|v| (v.length() - 1.0).abs() < 0.02));
    let (v0, v1) = (m.signed_volume(), lean.signed_volume());
    assert!((v1 - v0).abs() / v0.abs() < 0.01, "{v1} vs {v0}");
}

/// Two boxes that touch along an edge bound a volume, though four triangles meet there; with a
/// triangle gone, or turned, they do not.
#[test]
fn bodies_that_touch_along_an_edge_are_closed() {
    let cube = |x: f64, y: f64| {
        let at = |i: usize| Vec3::new(x + (i & 1) as f64, y + (i >> 1 & 1) as f64, (i >> 2) as f64);
        let quads = [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ];
        let triangles = quads
            .iter()
            .flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]]);
        TriMesh {
            vertices: (0..8).map(at).collect(),
            normals: Vec::new(),
            triangles: triangles.collect(),
        }
    };
    let mut m = cube(0.0, 0.0);
    assert!(m.is_watertight() && m.is_closed());
    m.append(&cube(1.0, 1.0));
    m.weld(1e-9);
    assert!(!m.is_watertight() && m.is_closed());
    assert!((m.signed_volume() - 2.0).abs() < 1e-12);
    let mut turned = m.clone();
    turned.triangles[3].swap(0, 1);
    assert!(!turned.is_closed());
    m.triangles.pop();
    assert!(!m.is_closed());
}
