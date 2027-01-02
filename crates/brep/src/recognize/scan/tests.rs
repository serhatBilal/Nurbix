use super::*;
use crate::boolean;
use crate::primitives::{box_part, cone_part, cylinder_part, sphere_part};
use crate::tess::{tessellate_part, TessParams};
use crate::topo::Part;
use crate::xform::Xform;
use nurbix_mesh::csg::BoolOp;
use nurbix_mesh::scan::{laid::sampled, Skin};

/// Numbers that look thrown, the same at every run.
struct Dice(u64);

impl Dice {
    fn next(&mut self) -> f64 {
        self.0 = (self.0.wrapping_mul(6364136223846793005)).wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    fn bell(&mut self) -> f64 {
        (-2.0 * self.next().max(1e-300).ln()).sqrt() * (std::f64::consts::TAU * self.next()).cos()
    }
}

/// The mesh of a scan of `part`: points `gap` apart, each up to some `noise` off.
fn measured(part: &Part, gap: f64, noise: f64) -> TriMesh {
    let mut params = TessParams::for_part(part);
    params.deflection = params.deflection.min(0.02 * gap);
    let (mut mesh, _) = tessellate_part(part, &params);
    mesh.weld(1e-6);
    let count = mesh.surface_area() / (gap * gap);
    let mut scan = sampled(&mesh, count as usize);
    let ways = scan.normals.clone().unwrap();
    let mut dice = Dice(11);
    for (p, n) in scan.points.iter_mut().zip(&ways) {
        *p += *n * (noise * dice.bell());
    }
    let how = Skin {
        cell: 1.3 * gap,
        smooth: 0.3,
        open: None,
    };
    scan.skin(how).unwrap()
}

fn at(p: Part, x: f64, y: f64, z: f64) -> Part {
    p.transformed(&Xform::translation(Vec3::new(x, y, z)))
}

/// 60 × 40 × 12 with a boss 24 across and 10 high round a bore of 12, and two holes of 7.
fn bracket() -> Part {
    let mut p = box_part(60.0, 40.0, 12.0);
    p = boolean(
        &p,
        &at(cylinder_part(12.0, 22.0), 20.0, 20.0, 0.0),
        BoolOp::Union,
    )
    .unwrap();
    p = boolean(
        &p,
        &at(cylinder_part(6.0, 40.0), 20.0, 20.0, -5.0),
        BoolOp::Subtract,
    )
    .unwrap();
    for y in [10.0, 30.0] {
        let hole = at(cylinder_part(3.5, 40.0), 50.0, y, -5.0);
        p = boolean(&p, &hole, BoolOp::Subtract).unwrap();
    }
    p
}

fn askew() -> Xform {
    let turn = Xform::rotation_about(unit(Vec3::new(0.3, -0.5, 0.8)), 0.7);
    turn.then(&Xform::translation(Vec3::new(13.0, -41.0, 7.5)))
}

fn radii(r: &Regions) -> Vec<f64> {
    let mut all: Vec<f64> = (r.faces.iter())
        .filter_map(|f| match f.shape {
            Some(Kind::Cylinder { r, .. }) => Some(r),
            _ => None,
        })
        .collect();
    all.sort_by(f64::total_cmp);
    all
}

#[test]
fn a_scanned_bracket_is_planes_and_cylinders_of_its_sizes() {
    let x = askew();
    let mesh = measured(&bracket().transformed(&x), 0.35, 0.04);
    let found = scan_faces(&mesh, Seek::default()).unwrap();
    let planes = (found.faces.iter()).filter(|f| matches!(f.shape, Some(Kind::Plane { .. })));
    assert_eq!(planes.count(), 7, "{:?}", found.faces);
    assert_eq!(found.faces.len(), 11);
    let sizes = radii(&found);
    for (got, want) in sizes.iter().zip([3.5, 3.5, 6.0, 12.0]) {
        assert!((got - want).abs() < 0.05, "{sizes:?}");
    }
    assert!(found.faces.iter().filter(|f| f.hollow).count() == 3);
    // every triangle has a face, and lies on it but at the edges
    assert_eq!(found.of.len(), found.mesh.triangles.len());
    assert!(found.faces.iter().all(|f| f.rms < 0.06 && f.bias < 0.03));

    // what they have in common
    let (even, ties) = found.evened(Some(0.5));
    let sizes = radii(&even);
    for (got, want) in sizes.iter().zip([3.5, 3.5, 6.0, 12.0]) {
        assert!((got - want).abs() < 1e-9, "{sizes:?}");
    }
    assert_eq!((ties.coaxial, ties.round), (2, 4), "{ties:?}");
    let ways: Vec<Vec3> = (even.faces.iter())
        .filter_map(|f| even::direction(&f.shape?))
        .collect();
    for a in &ways {
        for b in &ways {
            let d = a.dot(*b).abs();
            assert!(!(1e-9..=1.0 - 1e-9).contains(&d), "{d}");
        }
    }

    // and put on its axes: the corner of the block comes to the origin
    let (floor, side) = even.usual_seat().unwrap();
    let (o, ex, ez) = even.seat(floor, side, None).unwrap();
    let ey = ez.cross(ex);
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    for p in &even.mesh.vertices {
        let q = [ex, ey, ez].map(|e| (*p - o).dot(e));
        for k in 0..3 {
            lo[k] = lo[k].min(q[k]);
            hi[k] = hi[k].max(q[k]);
        }
    }
    assert!(lo.iter().all(|d| d.abs() < 0.3), "{lo:?}");
    let mut long = hi;
    long.sort_by(f64::total_cmp);
    for (got, want) in long.iter().zip([22.0, 40.0, 60.0]) {
        assert!((got - want).abs() < 0.3, "{long:?}");
    }
    // its section half way up the block: a rectangle and three circles
    let z = o + ez * 6.0;
    let cut = even.section(z, ex, ey);
    assert_eq!(cut.len(), 4, "{cut:?}");
    let mut rounds = Vec::new();
    for c in &cut {
        assert!(c.closed);
        match &c.pieces[..] {
            [Piece::Arc { r, .. }] => rounds.push(*r),
            four => {
                assert_eq!(four.len(), 4, "{four:?}");
                let mut sides: Vec<f64> = (four.iter())
                    .map(|p| {
                        assert!(matches!(p, Piece::Line(..)), "{p:?}");
                        let (a, b) = p.ends();
                        (b[0] - a[0]).hypot(b[1] - a[1])
                    })
                    .collect();
                sides.sort_by(f64::total_cmp);
                for (got, want) in sides.iter().zip([40.0, 40.0, 60.0, 60.0]) {
                    assert!((got - want).abs() < 0.06, "{sides:?}");
                }
            }
        }
    }
    rounds.sort_by(f64::total_cmp);
    for (got, want) in rounds.iter().zip([3.5, 3.5, 6.0]) {
        assert!((got - want).abs() < 1e-6, "{rounds:?}");
    }
}

#[test]
fn a_scanned_bracket_is_made_the_solid_it_was() {
    let part = bracket().transformed(&askew());
    let found = scan_faces(&measured(&part, 0.35, 0.04), Seek::default()).unwrap();
    let made = found.evened(Some(0.5)).0.solid("bracket").unwrap();
    // no more faces than there are, each of them exact
    assert_eq!(made.part.faces.len(), 11);
    assert_eq!((made.free, made.strips, made.given_up.len()), (0, 0, 0));
    assert_eq!(
        (made.count.planes, made.count.cylinders, made.count.facets),
        (7, 4, 0)
    );
    let mesh = |p: &Part| {
        let mut m = tessellate_part(p, &TessParams::for_part(p)).0;
        m.weld(1e-6);
        m
    };
    let (got, want) = (mesh(&made.part), mesh(&part));
    assert!(got.is_watertight());
    let off = got.signed_volume() / want.signed_volume() - 1.0;
    assert!(off.abs() < 2e-3, "{off}");
    // every edge is a line or a circle, and lies on both its faces
    for f in &made.part.faces {
        for c in f.loops.iter().flat_map(|l| &l.coedges) {
            let curve = &c.edge.curve;
            assert!(
                matches!(
                    curve,
                    crate::geom::Curve::Line { .. } | crate::geom::Curve::Circle { .. }
                ),
                "{curve:?}"
            );
        }
    }
    assert!(made.off[0] < 0.08 && made.off[2] < 0.5, "{:?}", made.off);

    // a mesh with a hole in it is none
    let mut open = found.clone();
    let keep = open.mesh.triangles.len() - 40;
    open.mesh.triangles.truncate(keep);
    open.of.truncate(keep);
    assert!(open.solid("open").unwrap_err().contains("open"));
}

#[test]
fn a_scan_with_a_freeform_side_is_exact_elsewhere() {
    // a block whose top waves
    let (nx, ny) = (160u32, 120u32);
    let d = 0.25;
    let mut mesh = TriMesh::default();
    let mut dice = Dice(5);
    let mut at = std::collections::HashMap::new();
    let mut corner = |mesh: &mut TriMesh, i: u32, j: u32, k: u32| -> u32 {
        *at.entry((i, j, k)).or_insert_with(|| {
            let (x, y) = (f64::from(i) * d, f64::from(j) * d);
            let top = 10.0 + 1.5 * (x * 0.4).sin() * (y * 0.35).cos();
            let z = top * f64::from(k) / 40.0;
            let n = 0.01;
            mesh.vertices.push(Vec3::new(
                x + n * dice.bell(),
                y + n * dice.bell(),
                z + n * dice.bell(),
            ));
            mesh.vertices.len() as u32 - 1
        })
    };
    let mut quad = |q: [(u32, u32, u32); 4]| {
        let c = q.map(|(i, j, k)| corner(&mut mesh, i, j, k));
        mesh.triangles
            .extend([[c[0], c[1], c[2]], [c[0], c[2], c[3]]]);
    };
    for i in 0..nx {
        for j in 0..ny {
            quad([(i, j, 0), (i, j + 1, 0), (i + 1, j + 1, 0), (i + 1, j, 0)]);
            quad([
                (i, j, 40),
                (i + 1, j, 40),
                (i + 1, j + 1, 40),
                (i, j + 1, 40),
            ]);
        }
        for k in 0..40 {
            quad([(i, 0, k), (i + 1, 0, k), (i + 1, 0, k + 1), (i, 0, k + 1)]);
            quad([
                (i, ny, k),
                (i, ny, k + 1),
                (i + 1, ny, k + 1),
                (i + 1, ny, k),
            ]);
        }
    }
    for j in 0..ny {
        for k in 0..40 {
            quad([(0, j, k), (0, j, k + 1), (0, j + 1, k + 1), (0, j + 1, k)]);
            quad([
                (nx, j, k),
                (nx, j + 1, k),
                (nx, j + 1, k + 1),
                (nx, j, k + 1),
            ]);
        }
    }
    assert!(mesh.is_watertight() && mesh.signed_volume() > 0.0);
    let found = scan_faces(&mesh, Seek::default()).unwrap().evened(None).0;
    let made = found.solid("waves").unwrap();
    assert_eq!(made.count.planes, 5, "{:?}", found.faces);
    assert_eq!((made.free, made.count.facets), (1, 1), "{:?}", made.count);
    let got = tessellate_part(&made.part, &TessParams::for_part(&made.part)).0;
    let off = got.signed_volume() / mesh.signed_volume() - 1.0;
    assert!(off.abs() < 1e-3, "{off}");
}

#[test]
fn faces_at_a_slight_angle_and_a_small_step_stay_two() {
    // a wedge leaning 4°, beside a step of 0.5
    let wedge = at(box_part(60.0, 40.0, 20.0), 0.0, 0.0, 0.0);
    let lean = Xform::rotation_about(Vec3::new(0.0, 1.0, 0.0), 4f64.to_radians());
    let lid = at(box_part(200.0, 200.0, 50.0), -100.0, -100.0, 0.0).transformed(&lean);
    let p = boolean(&wedge, &at(lid, 0.0, 0.0, 16.0), BoolOp::Subtract).unwrap();
    let p = boolean(
        &p,
        &at(box_part(25.0, 60.0, 30.0), 35.0, -10.0, 11.0),
        BoolOp::Subtract,
    )
    .unwrap();
    let p = boolean(
        &p,
        &at(box_part(25.0, 20.0, 30.0), 35.0, 20.0, 10.5),
        BoolOp::Subtract,
    )
    .unwrap();
    let found = scan_faces(&measured(&p, 0.35, 0.04), Seek::default()).unwrap();
    let (even, _) = found.evened(Some(0.5));
    let mut ups: Vec<(f64, f64)> = (even.faces.iter())
        .filter_map(|f| match f.shape? {
            Kind::Plane { n, o } if n.z > 0.9 => Some((o.z, n.z.clamp(-1.0, 1.0).acos())),
            _ => None,
        })
        .collect();
    ups.sort_by(|a, b| a.0.total_cmp(&b.0));
    assert_eq!(ups.len(), 3, "{ups:?}");
    assert!(
        (ups[0].0 - 10.5).abs() < 0.02 && (ups[1].0 - 11.0).abs() < 0.02,
        "{ups:?}"
    );
    assert!((ups[2].1.to_degrees() - 4.0).abs() < 0.1, "{ups:?}");
}

#[test]
fn a_ball_a_cone_and_a_freeform_bump_are_told_apart() {
    let ball = scan_faces(&measured(&sphere_part(10.0), 0.3, 0.03), Seek::default()).unwrap();
    assert_eq!(ball.faces.len(), 1);
    assert!(
        matches!(ball.faces[0].shape, Some(Kind::Sphere { r, .. }) if (r - 10.0).abs() < 0.02),
        "{:?}",
        ball.faces
    );
    let cone = measured(&cone_part(10.0, 15.0), 0.3, 0.03);
    let cone = scan_faces(&cone, Seek::default()).unwrap();
    assert_eq!(cone.faces.len(), 2, "{:?}", cone.faces);
    let semi = cone.faces.iter().find_map(|f| match f.shape? {
        Kind::Cone { semi, .. } => Some(semi),
        _ => None,
    });
    assert!((semi.unwrap() - (10.0f64 / 15.0).atan()).abs() < 0.005);

    // a sheet with waves: no face of it may claim to be a plane or round
    let wave = |x: f64, y: f64| 2.0 * (x * 0.35).sin() * (y * 0.3).cos() + 0.02 * x * y;
    let n = 120;
    let mut mesh = TriMesh::default();
    let mut dice = Dice(3);
    for j in 0..=n {
        for i in 0..=n {
            let (x, y) = (f64::from(i) * 0.25, f64::from(j) * 0.25);
            let z = wave(x, y) + 0.01 * dice.bell();
            mesh.vertices.push(Vec3::new(x, y, z));
        }
    }
    for j in 0..n as u32 {
        for i in 0..n as u32 {
            let a = j * (n as u32 + 1) + i;
            let (b, c, d) = (a + 1, a + n as u32 + 1, a + n as u32 + 2);
            mesh.triangles.extend([[a, b, d], [a, d, c]]);
        }
    }
    let wavy = scan_faces(&mesh, Seek::default()).unwrap();
    let whole: f64 = wavy.faces.iter().map(|f| f.area).sum();
    let free: f64 = (wavy.faces.iter())
        .filter(|f| f.shape.is_none())
        .map(|f| f.area)
        .sum();
    assert!(free > 0.9 * whole, "{free} of {whole}: {:?}", wavy.faces);
}

#[test]
fn what_is_no_part_is_refused() {
    assert!(scan_faces(&TriMesh::default(), Seek::default()).is_err());
    let flat = TriMesh {
        vertices: vec![Vec3::ZERO; 3],
        triangles: vec![[0, 1, 2]; 60],
        ..Default::default()
    };
    assert!(scan_faces(&flat, Seek::default()).is_err());
}

/// Every edge of `part` that runs along z.
fn upright(part: &Part) -> Vec<usize> {
    let edges = part.edges();
    let along = |i: &usize| {
        let d = edges[*i].end - edges[*i].start;
        d.z.abs() > 1.0 && d.x.abs() + d.y.abs() < 1e-9
    };
    (0..edges.len()).filter(along).collect()
}

#[test]
fn small_roundings_are_measured_and_given_back() {
    let block = box_part(60.0, 40.0, 20.0);
    let gap = 0.5;
    for (size, hollow) in [(0.8, false), (1.0, false), (0.9, true)] {
        // (hollow: the inner edges of a pocket)
        let mut part = block.clone();
        if hollow {
            let tool = at(box_part(30.0, 20.0, 20.0), 15.0, 10.0, 8.0);
            part = boolean(&block, &tool, BoolOp::Subtract).unwrap();
        }
        let sharp = part.clone();
        let mut edges = upright(&part);
        if hollow {
            let all = part.edges();
            edges.retain(|i| all[*i].start.x > 1.0 && all[*i].start.x < 59.0);
        }
        assert_eq!(edges.len(), 4);
        part = crate::fillet::fillet_edges(&part, &edges, size).unwrap();
        let mesh = measured(&part, gap, 0.1 * gap);
        let found = scan_faces(&mesh, Seek::default()).unwrap();
        let (even, _) = found.evened(Some(0.5));
        let made = even.solid("block").unwrap().part;
        assert_eq!(
            made.faces.len(),
            sharp.faces.len(),
            "no round is a face yet"
        );
        // only those four, alike, near what they are
        let all = even.roundings(&made, None);
        let count: usize = all.iter().map(|r| r.edges.len()).sum();
        assert_eq!(count, 4, "{all:?}");
        assert!(all.iter().all(|r| r.size == all[0].size), "{all:?}");
        let off = all[0].size / size - 1.0;
        assert!(
            !all[0].chamfer && off.abs() < 0.13,
            "{size} as {}",
            all[0].size
        );
        // to whole steps they are what they were, in one step
        let all = even.roundings(&made, Some(size));
        let said = std::cell::Cell::new(0);
        let told = |x: f64| {
            assert!((0.0..1.0).contains(&x));
            said.set(said.get() + 1);
        };
        let (steps, done, left) = round::rounded(&made, &all, 1e-3, &told);
        assert!(left.is_empty() && said.get() > 0);
        assert_eq!((steps.len(), steps[0].size), (1, size));
        assert_eq!(steps[0].edges.len(), 4);
        let volume = |p: &Part| {
            let mut fine = TessParams::for_part(p);
            fine.deflection = 1e-3;
            tessellate_part(p, &fine).0.signed_volume()
        };
        // what is missing is what the real part misses: (1 − π/4) r² an edge
        let took = volume(&made) - volume(&done);
        let real = volume(&sharp) - volume(&part);
        assert!((took / real - 1.0).abs() < 0.02, "{took} for {real}");
    }
    // and a part with sharp edges has none
    for gap in [0.5, 0.9] {
        let mesh = measured(&bracket(), gap, 0.15 * gap);
        let found = scan_faces(&mesh, Seek::default()).unwrap();
        let made = found.evened(Some(0.5)).0;
        let part = made.solid("bracket").unwrap().part;
        assert_eq!(made.roundings(&part, None), []);
    }
}
