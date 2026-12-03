//! `corner_probe file.step part face` — the face's coedge ends, their (u,v), and whether the
//! face's triangles have a vertex there.
use nurbix_brep::{tessellate_face, TessParams};
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let part = &model.parts[a[2].parse::<usize>().unwrap()];
    let f = &part.faces[a[3].parse::<usize>().unwrap()];
    let diag = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let p = TessParams::for_part(part);
    let m = tessellate_face(f, &p).unwrap();
    if std::env::var_os("FULL").is_some() {
        println!("surface {:?}", f.surface);
    }
    println!(
        "same_sense {} periods {:?} {:?}",
        f.same_sense,
        f.surface.period_u(),
        f.surface.period_v()
    );
    if let nurbix_brep::Surface::Nurbs(n) = &f.surface {
        let ((u0, u1), (v0, v1)) = (n.domain_u(), n.domain_v());
        println!(
            "domain u {u0}..{u1} v {v0}..{v1}; v-ends apart {:.3e}, u-ends apart {:.3e}",
            (n.point_at(u0, v0) - n.point_at(u0, v1)).length(),
            (n.point_at(u0, v0) - n.point_at(u1, v0)).length()
        );
    }
    {
        // which v (a period) the triangles cover
        let mut cover = [0.0f64; 20];
        for t in 0..m.triangles.len() {
            let [a, b, c] = m.triangle_vertices(t);
            let (_, v) = f.surface.inverse((a + b + c) * (1.0 / 3.0), None);
            let k = ((v.rem_euclid(1.0)) * 20.0) as usize;
            cover[k.min(19)] += 0.5 * (b - a).cross(c - a).length();
        }
        println!(
            "area by v/20: {:?}",
            cover
                .iter()
                .map(|x| (x * 10.0).round() / 10.0)
                .collect::<Vec<_>>()
        );
    }
    for (li, l) in f.loops.iter().enumerate() {
        let pts = l.polyline(p.deflection);
        let mut prev: Option<(f64, f64)> = None;
        let uvs: Vec<(f64, f64)> = pts
            .iter()
            .map(|q| {
                let r = f.surface.inverse(*q, prev);
                prev = Some(r);
                r
            })
            .collect();
        let off = pts
            .iter()
            .zip(&uvs)
            .map(|(q, (u, v))| (f.surface.point(*u, *v) - *q).length())
            .fold(0.0f64, f64::max);
        let (ul, uh) = uvs
            .iter()
            .fold((f64::MAX, f64::MIN), |a, q| (a.0.min(q.0), a.1.max(q.0)));
        let (vl, vh) = uvs
            .iter()
            .fold((f64::MAX, f64::MIN), |a, q| (a.0.min(q.1), a.1.max(q.1)));
        let jumps = uvs
            .windows(2)
            .filter(|w| (w[1].1 - w[0].1).abs() > 0.5 || (w[1].0 - w[0].0).abs() > 0.5)
            .count();
        println!("loop {li}: {} pts, u {ul:.4}..{uh:.4} v {vl:.4}..{vh:.4}, jumps {jumps}, worst inverse miss {off:.2e}", pts.len());
        if std::env::var_os("UVALL").is_some() {
            let n = uvs.len();
            let o = |a: (f64, f64), b: (f64, f64), c: (f64, f64)| {
                (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
            };
            for i in 0..n {
                for j in i + 2..n {
                    if i == 0 && j == n - 1 {
                        continue;
                    }
                    let (a, b, c, d) = (uvs[i], uvs[(i + 1) % n], uvs[j], uvs[(j + 1) % n]);
                    if o(a, b, c) * o(a, b, d) < 0.0 && o(c, d, a) * o(c, d, b) < 0.0 {
                        println!("    crossing: segment {i} ({:.9},{:.9})-({:.9},{:.9}) and {j} ({:.9},{:.9})-({:.9},{:.9})", a.0, a.1, b.0, b.1, c.0, c.1, d.0, d.1);
                    }
                }
            }
        }
        if std::env::var_os("BRUTE").is_some() {
            if let nurbix_brep::Surface::Nurbs(n) = &f.surface {
                let ((u0, u1), (v0, v1)) = (n.domain_u(), n.domain_v());
                for (k, (q, (u, v))) in pts.iter().zip(&uvs).enumerate() {
                    let miss = (f.surface.point(*u, *v) - *q).length();
                    if miss < 1e-4 {
                        continue;
                    }
                    let mut best = (f64::MAX, 0.0, 0.0);
                    for i in 0..=400 {
                        for j in 0..=400 {
                            let (a, b) = (
                                u0 + (u1 - u0) * i as f64 / 400.0,
                                v0 + (v1 - v0) * j as f64 / 400.0,
                            );
                            let d = (n.point_at(a, b) - *q).length();
                            if d < best.0 {
                                best = (d, a, b);
                            }
                        }
                    }
                    let fresh = f.surface.inverse(*q, None);
                    println!("    point {k}: inverse ({u:.4}, {v:.4}) miss {miss:.2e}; without a hint ({:.4}, {:.4}) miss {:.2e}; brute ({:.4}, {:.4}) {:.2e}", fresh.0, fresh.1, (f.surface.point(fresh.0, fresh.1) - *q).length(), best.1, best.2, best.0);
                }
            }
        }
        let bad: Vec<usize> = pts
            .iter()
            .zip(&uvs)
            .enumerate()
            .filter(|(_, (q, (u, v)))| (f.surface.point(*u, *v) - **q).length() > 1e-3)
            .map(|(i, _)| i)
            .collect();
        if !bad.is_empty() {
            let fresh: Vec<f64> = bad
                .iter()
                .map(|&i| {
                    let (u, v) = f.surface.inverse(pts[i], None);
                    (f.surface.point(u, v) - pts[i]).length()
                })
                .collect();
            println!(
                "  {} points off by >1e-3: first {:?}, uv {:?}; without hint off by {:.2e}..{:.2e}",
                bad.len(),
                bad.first(),
                uvs[bad[0]],
                fresh.iter().cloned().fold(f64::MAX, f64::min),
                fresh.iter().cloned().fold(0.0, f64::max)
            );
        }
        if std::env::var_os("UV").is_some() {
            for (q, uv) in pts.iter().zip(&uvs).step_by(4) {
                println!("   {uv:.4?} {q:.3?}");
            }
        }
        for ce in &l.coedges {
            let e = &ce.edge;
            let q = if ce.forward { e.start } else { e.end };
            let (u, v) = f.surface.inverse(q, None);
            let near = m
                .vertices
                .iter()
                .map(|w| (*w - q).length())
                .fold(f64::MAX, f64::min);
            println!("loop {li} start {q:?} uv ({u:.4},{v:.4}) mesh vertex at {:.2e}; curve {:?} range {:?} fwd {}", near / diag, std::mem::discriminant(&e.curve), e.range(), ce.forward);
        }
    }
}
