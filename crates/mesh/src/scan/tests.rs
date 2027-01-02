use super::join::{find, Place};
use super::*;
use std::collections::HashMap;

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

/// Points thrown on a mesh's faces, with noise along the normal.
fn thrown(m: &TriMesh, n: usize, noise: f64, seed: u64) -> Scan {
    let mut dice = Dice(seed);
    let area = |t: usize| {
        let [a, b, c] = m.triangle_vertices(t);
        0.5 * (b - a).cross(c - a).length()
    };
    let mut sums = Vec::with_capacity(m.triangles.len());
    let mut sum = 0.0;
    for t in 0..m.triangles.len() {
        sum += area(t);
        sums.push(sum);
    }
    let points = (0..n)
        .map(|_| {
            let to = dice.next() * sum;
            let t = sums.partition_point(|s| *s < to).min(sums.len() - 1);
            let [a, b, c] = m.triangle_vertices(t);
            let (mut u, mut v) = (dice.next(), dice.next());
            if u + v > 1.0 {
                (u, v) = (1.0 - u, 1.0 - v);
            }
            let out = m.face_normal(t).unwrap_or(Vec3::ZERO);
            a + (b - a) * u + (c - a) * v + out * (noise * dice.bell())
        })
        .collect();
    Scan {
        points,
        normals: None,
    }
}

fn block(x: f64, y: f64, z: f64) -> TriMesh {
    crate::shapes::cuboid(x, y, z)
}

fn closed(m: &TriMesh) -> bool {
    let mut edges: HashMap<(u32, u32), i32> = HashMap::new();
    for t in &m.triangles {
        for k in 0..3 {
            *edges.entry((t[k], t[(k + 1) % 3])).or_default() += 1;
        }
    }
    (edges.iter()).all(|((a, b), n)| *n == 1 && edges.get(&(*b, *a)) == Some(&1))
}

/// How far the corners of `m` lie from `of`, on the whole and at most; and the other way.
fn off(m: &TriMesh, of: &TriMesh) -> (f64, f64) {
    let d = crate::deviation::distances(of, &m.vertices);
    let n = d.len().max(1) as f64;
    let rms = (d.iter().map(|d| d * d).sum::<f64>() / n).sqrt();
    (rms, d.iter().map(|d| d.abs()).fold(0.0, f64::max))
}

#[test]
fn a_ball_of_points_comes_back_closed_and_true() {
    let ball = crate::shapes::sphere(20.0, 256);
    let scan = thrown(&ball, 60_000, 0.0, 3);
    let s = scan.spacing();
    let t = std::time::Instant::now();
    let m = scan
        .skin(Skin {
            cell: 1.2 * s,
            smooth: 0.3,
            open: None,
        })
        .unwrap();
    let (rms, most) = off(&m, &ball);
    println!(
        "spacing {s:.3} {} triangles rms {rms:.4} most {most:.4} {:?}",
        m.triangles.len(),
        t.elapsed()
    );
    assert!(closed(&m));
    let want = ball.signed_volume();
    assert!(
        (m.signed_volume() / want - 1.0).abs() < 0.003,
        "{} {want}",
        m.signed_volume()
    );
    assert!(rms < 0.1 * s && most < 0.6 * s);
}

#[test]
fn a_noisy_block_with_a_gap_comes_back_closed() {
    let b = block(60.0, 40.0, 20.0);
    let mut scan = thrown(&b, 120_000, 0.03, 9);
    // (nothing seen on a patch of the underside, and some points in the air)
    let lo = scan.bounds().unwrap().0;
    scan.points
        .retain(|p| !(p.z < lo.z + 0.5 && (*p - lo - Vec3::new(30.0, 20.0, 0.0)).length() < 8.0));
    let n = scan.points.len();
    let mut dice = Dice(4);
    for _ in 0..300 {
        scan.points.push(
            lo + Vec3::new(
                dice.next() * 90.0 - 15.0,
                dice.next() * 60.0 - 10.0,
                dice.next() * 50.0 - 15.0,
            ),
        );
    }
    let clean = scan.cleaned(3.0);
    println!(
        "{} of {} left, {} thrown",
        clean.points.len(),
        scan.points.len(),
        n
    );
    assert!(clean.points.len() > n * 99 / 100 && clean.points.len() < n + 60);
    let s = clean.spacing();
    let t = std::time::Instant::now();
    let m = clean
        .skin(Skin {
            cell: 1.3 * s,
            smooth: 0.5,
            open: None,
        })
        .unwrap();
    let (rms, most) = off(&m, &b);
    println!(
        "spacing {s:.3} {} triangles rms {rms:.4} most {most:.4} vol {} {:?}",
        m.triangles.len(),
        m.signed_volume(),
        t.elapsed()
    );
    assert!(closed(&m));
    assert!((m.signed_volume() / 48000.0 - 1.0).abs() < 0.01);
    let open = clean
        .skin(Skin {
            cell: 1.3 * s,
            smooth: 0.5,
            open: Some(4.0 * s),
        })
        .unwrap();
    assert!(!closed(&open) && open.triangles.len() > m.triangles.len() * 9 / 10);
}

#[test]
fn a_scan_is_found_on_its_part() {
    // a bracket: two blocks of different size, one on the other
    let mut b = block(60.0, 40.0, 10.0);
    let mut up = block(12.0, 25.0, 30.0);
    up.vertices
        .iter_mut()
        .for_each(|v| *v += Vec3::new(5.0, 3.0, 10.0));
    b.append(&up);
    let part = thrown(&b, 40_000, 0.0, 21);
    let mut dice = Dice(77);
    for k in 0..6 {
        let w = Vec3::new(dice.next() - 0.5, dice.next() - 0.5, dice.next() - 0.5) * 6.0;
        let away = Place::default();
        let away = Place {
            t: Vec3::new(100.0, -30.0, 12.0),
            ..turned(w, away)
        };
        let mut scan = thrown(&b, 30_000, 0.02, 50 + k);
        if k > 2 {
            // (only one side of it was seen)
            scan.points.retain(|p| p.x + 0.4 * p.y < 45.0);
        }
        scan.points.iter_mut().for_each(|p| *p = away.point(*p));
        let t = std::time::Instant::now();
        let first = find(&scan, &part, true, &|_| 0.0).expect("a place");
        let took = t.elapsed();
        let onto = join::Cloud::new(&part);
        let fit = join::settle(&scan, &onto, first.place, 3.0, 0.3);
        let whole = away.then(&fit.place);
        let corner = [
            Vec3::ZERO,
            Vec3::new(60.0, 40.0, 0.0),
            Vec3::new(0.0, 0.0, 40.0),
        ];
        let miss = corner.map(|c| (whole.point(c) - c).length());
        println!(
            "{k}: first {:.3} {:.3} then {:.4} {:.3} miss {miss:.3?} {took:?} {:?}",
            first.share,
            first.rms,
            fit.share,
            fit.rms,
            t.elapsed()
        );
        assert!(miss.iter().all(|m| *m < 0.05), "{k} {miss:?}");
    }
}

fn turned(w: Vec3, p: Place) -> Place {
    let a = w.length();
    let u = w * (1.0 / a);
    let of = |v: Vec3| v * a.cos() + u.cross(v) * a.sin() + u * (u.dot(v) * (1.0 - a.cos()));
    let c = [
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    ]
    .map(of);
    Place {
        r: [
            [c[0].x, c[1].x, c[2].x],
            [c[0].y, c[1].y, c[2].y],
            [c[0].z, c[1].z, c[2].z],
        ],
        ..p
    }
}
