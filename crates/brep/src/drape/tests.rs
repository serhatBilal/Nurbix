use super::*;
use crate::subd::body;
use crate::{tessellate_part, TessParams};
use nurbix_nurbs::Vec3;

fn plain(faces: usize) -> Drape {
    Drape {
        faces,
        even: 0.001,
        within: None,
        sharp: Some(35f64.to_radians()),
    }
}

/// The corners of a fine mesh put off it by up to `by`, always the same way.
fn rough(mut m: TriMesh, by: f64) -> TriMesh {
    m.weld(1e-9);
    m.compute_normals();
    let mut k = 9u64;
    for (p, n) in m.vertices.iter_mut().zip(&m.normals) {
        k = (k.wrapping_mul(6364136223846793005)).wrapping_add(1442695040888963407);
        *p += *n * (by * ((k >> 11) as f64 / (1u64 << 52) as f64 - 1.0));
    }
    m.normals.clear();
    m
}

fn volume(d: &Draped) -> f64 {
    let (part, _) = body(&d.cage, "x").unwrap();
    let (mut m, _) = tessellate_part(&part, &TessParams::for_part(&part));
    m.weld(1e-6);
    assert!(m.is_watertight());
    m.signed_volume()
}

#[test]
fn a_ball_is_covered_with_quads_that_lie_on_it() {
    let ball = rough(Cage::ball(20.0).quick(60_000).unwrap(), 0.02);
    let want = ball.signed_volume();
    let d = draped(&ball, &plain(150)).unwrap();
    let n = d.cage.faces.len();
    assert!((90..220).contains(&n), "{n}");
    let quads = d.cage.faces.iter().filter(|c| c.len() == 4).count();
    assert!(10 * quads > 8 * n, "{quads} of {n}");
    assert!(d.cage.sharp.is_empty());
    assert!(d.off[1] < 0.05, "{:?}", d.off);
    assert!((volume(&d) / want - 1.0).abs() < 2e-3);
    // the same again
    let again = draped(&ball, &plain(150)).unwrap();
    assert_eq!(again.cage, d.cage);
    // as many faces as it takes
    let near = Drape {
        within: Some(0.02),
        ..plain(40)
    };
    let d = draped(&ball, &near).unwrap();
    assert!(d.off[1] <= 0.02 && d.cage.faces.len() > 60, "{:?}", d.off);
}

#[test]
fn the_edges_of_a_box_stay_sharp() {
    // (a mesh of twelve triangles, and a fine rough one)
    let plainly = nurbix_mesh::shapes::cuboid(30.0, 20.0, 10.0);
    let fine = {
        let mut m = plainly.clone();
        m.weld(1e-9);
        rough(split_long(&m, 0.5), 0.02)
    };
    for m in [plainly, fine] {
        let d = draped(&m, &plain(120)).unwrap();
        assert_eq!(d.cage.corners.len(), 8);
        // all the way along its twelve edges
        let long: f64 = (d.cage.sharp.iter())
            .map(|[a, b]| (d.cage.points[*a as usize] - d.cage.points[*b as usize]).length())
            .sum();
        assert!((long - 240.0).abs() < 1.0, "{long}");
        assert!((volume(&d) / 6000.0 - 1.0).abs() < 3e-3);
        assert!(d.off[1] < 0.05, "{:?}", d.off);
    }
}

#[test]
fn an_open_sheet_keeps_its_border() {
    let mut m = TriMesh::default();
    let n = 60u32;
    for i in 0..=n {
        for j in 0..=n {
            let (x, y) = (i as f64 * 0.5, j as f64 * 0.5);
            m.vertices
                .push(Vec3::new(x, y, 0.01 * (x - 15.0) * (x - 15.0) + 0.05 * y));
        }
    }
    for i in 0..n {
        for j in 0..n {
            let p = |i: u32, j: u32| i * (n + 1) + j;
            m.triangles.push([p(i, j), p(i + 1, j), p(i + 1, j + 1)]);
            m.triangles.push([p(i, j), p(i + 1, j + 1), p(i, j + 1)]);
        }
    }
    let d = draped(&m, &plain(100)).unwrap();
    let sides = d.cage.sides().unwrap();
    assert!(!d.cage.is_closed(&sides));
    assert!(d.off[2] < 0.05, "{:?}", d.off);
    let limit = d.cage.quick(5000).unwrap();
    let (lo, hi) = limit.bounds().unwrap();
    assert!((hi.x - lo.x - 30.0).abs() < 0.2 && (hi.y - lo.y - 30.0).abs() < 0.2);
    assert!((limit.surface_area() / m.surface_area() - 1.0).abs() < 0.01);
}

#[test]
fn what_is_no_sheet_is_refused() {
    assert!(draped(&TriMesh::default(), &plain(100)).is_err());
    // three triangles on one edge
    let v = |x, y, z| Vec3::new(x, y, z);
    let m = TriMesh {
        vertices: vec![
            v(0.0, 0.0, 0.0),
            v(0.0, 0.0, 9.0),
            v(9.0, 0.0, 0.0),
            v(-9.0, 5.0, 0.0),
            v(-9.0, -5.0, 0.0),
        ],
        triangles: vec![[0, 2, 1], [0, 1, 3], [0, 1, 4]],
        ..Default::default()
    };
    let e = draped(&m, &plain(100)).unwrap_err();
    assert!(e.contains("repair"), "{e}");
}
