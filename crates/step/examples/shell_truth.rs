//! `shell_truth part.step index shell.step thickness [points]` — whether a saved closed shell has
//! its wall where it should be, told by points spread over the solid and their distance from it
//! alone: none nearer than the thickness may lie in the cavity, and what lies deeper and is wall
//! all the same (the filled corners behind hollow edges) is given as a volume, with how deep.
use nurbix_brep::deviation::distances as distances_to;
use nurbix_brep::{tessellate_part, TessParams};
use nurbix_mesh::deviation::distances;
use nurbix_nurbs::Vec3;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let read = |f: &str, k: usize| {
        let model = nurbix_step::read_step(&std::fs::read_to_string(f).unwrap()).unwrap();
        model.parts[k].clone()
    };
    let (part, shell) = (read(&a[1], a[2].parse().unwrap()), read(&a[3], 0));
    let t: f64 = a[4].parse().unwrap();
    assert!(t > 0.0, "the thickness is a length, not a fraction: {t}");
    let n: usize = a.get(5).map_or(400_000, |s| s.parse().unwrap());
    let fine = TessParams {
        deflection: 5e-3 * t,
        max_angle: 0.15,
        refine: true,
    };
    let [solid, wall] = [&part, &shell].map(|p| {
        let (mut m, rep) = tessellate_part(p, &fine);
        let (lo, hi) = m.bounds().unwrap();
        m.weld(1e-6 * (hi - lo).length());
        println!(
            "faces {} failed {} watertight {} volume {:.2}",
            p.faces.len(),
            rep.failed_faces,
            m.is_watertight(),
            m.signed_volume()
        );
        m
    });
    let (lo, hi) = solid.bounds().unwrap();
    let span = hi - lo;
    // (an even spread: the additive recurrence of the plastic number)
    let g = 1.220_744_084_605_76_f64;
    let points: Vec<Vec3> = (1..=n)
        .map(|k| {
            let at = |p: i32| (0.5 + k as f64 / g.powi(p)).fract();
            lo + Vec3::new(span.x * at(1), span.y * at(2), span.z * at(3))
        })
        .collect();
    let inside: Vec<(Vec3, f64)> = (points.iter().copied())
        .zip(distances(&solid, &points))
        .filter(|x| x.1 < 0.0)
        .map(|(p, d)| (p, -d))
        .collect();
    let at: Vec<Vec3> = inside.iter().map(|x| x.0).collect();
    let off = distances(&wall, &at);
    let each = span.x * span.y * span.z / n as f64;
    let slack = 0.01 * t;
    let (mut thin, mut deep, mut wall_by_depth, mut most) = (Vec::new(), Vec::new(), 0, 0.0f64);
    for ((p, d), o) in inside.iter().zip(&off) {
        wall_by_depth += usize::from(*d < t);
        if *d < t - slack && *o > slack {
            thin.push((*p, *d, *o));
        }
        if *d > t + slack && *o < -slack {
            most = most.max(*d);
            deep.push((*p, *d, *o));
        }
    }
    // (what the triangles say of thin places is asked of the faces themselves)
    let at: Vec<Vec3> = thin.iter().map(|x| x.0).collect();
    let (deep_in, off) = (distances_to(&part, &at).0, distances_to(&shell, &at).0);
    let mut told = deep_in
        .iter()
        .zip(&off)
        .map(|(d, o)| -d < t - slack && *o > slack);
    thin.retain(|_| told.next().unwrap());
    println!(
        "points inside {} (volume {:.2}); nearer than the wall {:.2}; cavity too near at {}; wall deeper {:.2}, deepest {:.3} walls",
        inside.len(),
        inside.len() as f64 * each,
        wall_by_depth as f64 * each,
        thin.len(),
        deep.len() as f64 * each,
        most / t
    );
    thin.sort_by(|x, y| x.1.total_cmp(&y.1));
    deep.sort_by(|x, y| y.1.total_cmp(&x.1));
    for (what, all) in [("too near", &thin), ("deep", &deep)] {
        for (p, d, o) in all.iter().take(12) {
            // (and off the faces themselves, not their triangles)
            let [e, f] = [&part, &shell].map(|s| distances_to(s, &[*p]).0[0]);
            println!(
                "  {what} ({:.3} {:.3} {:.3}) r {:.3} depth {d:.4} (exact {:.4}) off the shell {o:.4} ({f:.4})",
                p.x,
                p.y,
                p.z,
                p.x.hypot(p.y),
                -e
            );
        }
    }
}
