//! `section_sweep files…`: every solid part of STEP files cut through its middle along X, Y
//! and Z, on its faces (`cutaway::section`) and on its triangles, and the areas compared.
use nurbix_brep::hlr::HlrBody;
use nurbix_brep::{tessellate_part, TessParams};
use nurbix_mesh::drawing::{cut_view, Body, CutSpec, View, ViewSpec};
use nurbix_nurbs::Vec3;

fn area(v: &View) -> f64 {
    let one = |l: &Vec<[f64; 2]>| {
        l.windows(2)
            .map(|w| 0.5 * (w[0][0] * w[1][1] - w[1][0] * w[0][1]))
            .sum::<f64>()
    };
    v.regions
        .iter()
        .map(|r| r.iter().map(one).sum::<f64>().abs())
        .sum()
}

fn main() {
    let files: Vec<String> = std::env::args().skip(1).collect();
    let next = std::sync::atomic::AtomicUsize::new(0);
    std::thread::scope(|s| {
        for _ in 0..6 {
            s.spawn(|| loop {
                let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                let Some(file) = files.get(i) else { break };
                let name = file.rsplit('/').next().unwrap_or(file);
                let Ok(text) = std::fs::read_to_string(file) else {
                    continue;
                };
                let Ok(model) = nurbix_step::read_step(&text) else {
                    continue;
                };
                for (k, part) in model.parts.iter().enumerate().take(12) {
                    let (mesh, _) = tessellate_part(part, &TessParams::for_part(part));
                    let Some((lo, hi)) = mesh.bounds() else {
                        continue;
                    };
                    let mut welded = mesh.clone();
                    welded.weld((hi - lo).length() * 1e-9);
                    if !welded.is_watertight() {
                        continue;
                    }
                    for (axis, dir) in [
                        Vec3::new(1.0, 0.0, 0.0),
                        Vec3::new(0.0, 1.0, 0.0),
                        Vec3::new(0.0, 0.0, 1.0),
                    ]
                    .into_iter()
                    .enumerate()
                    {
                        let up = if axis == 2 {
                            Vec3::new(0.0, 1.0, 0.0)
                        } else {
                            Vec3::new(0.0, 0.0, 1.0)
                        };
                        let cut = CutSpec {
                            spec: ViewSpec { name: "s", dir, up },
                            across: up,
                            bands: vec![(
                                f64::NEG_INFINITY,
                                f64::INFINITY,
                                0.5 * (lo + hi).dot(dir),
                            )],
                            turn: None,
                        };
                        let body = Body {
                            mesh: &mesh,
                            edges: &[],
                        };
                        let t0 = std::time::Instant::now();
                        let mut m = area(&cut_view(&[body], &cut));
                        if std::env::var_os("BESIDE").is_some() {
                            // the triangles a little beside the plane, on both sides of it
                            let near = |d: f64| {
                                let mut c = cut.clone();
                                c.bands[0].2 += d * (hi - lo).length();
                                let body = Body {
                                    mesh: &mesh,
                                    edges: &[],
                                };
                                area(&cut_view(&[body], &c))
                            };
                            print!("{m} {} {} ", near(-1e-5), near(1e-5));
                            m = near(1e-5);
                        }
                        let t1 = std::time::Instant::now();
                        let e = nurbix_brep::cutaway::section(&[HlrBody::Brep(part)], &cut);
                        let t2 = std::time::Instant::now();
                        let said = match &e {
                            None => "REFUSED".to_string(),
                            Some(v) => {
                                let off = (area(v) - m).abs() / m.max(1e-9);
                                format!(
                                    "{} {off:.5} {}",
                                    if off < 0.01 { "ok" } else { "OFF" },
                                    area(v)
                                )
                            }
                        };
                        println!(
                            "{said} {name}#{k} {} faces={} mesh {:?} exact {:?}",
                            ["x", "y", "z"][axis],
                            part.faces.len(),
                            t1 - t0,
                            t2 - t1
                        );
                    }
                }
            });
        }
    });
}
