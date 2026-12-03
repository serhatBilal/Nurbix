//! `info3dm file.3dm...` — what the reader makes of each file: parts, faces, closedness, volume.
use nurbix_brep::{tessellate_part, TessParams};
fn main() {
    for path in std::env::args().skip(1) {
        let data = std::fs::read(&path).unwrap();
        match nurbix_3dm::read_3dm(&data) {
            Ok(m) => {
                println!(
                    "{path}: {} parts, {} layers, {} warnings",
                    m.parts.len(),
                    m.layers.len(),
                    m.warnings.len()
                );
                for w in m.warnings.iter().take(
                    std::env::var("WARN")
                        .ok()
                        .and_then(|v| v.parse().ok())
                        .unwrap_or(6),
                ) {
                    println!("  ! {w}");
                }
                println!("  layers {:?}", m.layers);
                for (t, name, ..) in &m.meshes {
                    let mut w = t.clone();
                    w.weld(1e-9);
                    println!(
                        "  mesh '{name}': {} vertices, {} triangles, closed {}",
                        t.vertices.len(),
                        t.triangles.len(),
                        w.is_watertight()
                    );
                }
                for o in &m.parts {
                    let (p, name, layer) = (&o.part, &o.name, &o.layer);
                    // as the app takes it: REPAIR turns faces the file gives the wrong sense,
                    // HEALED mends the faces where they meet
                    let fixed = std::env::var_os("REPAIR")
                        .and_then(|_| nurbix_brep::repair::repair_orientation(p))
                        .map(|r| r.0);
                    let p = fixed.as_ref().unwrap_or(p);
                    let (mut t, rep) = if std::env::var_os("HEALED").is_some() {
                        let (m, _, r) =
                            nurbix_brep::tessellate_part_healed(p, &TessParams::for_part(p));
                        (m, r)
                    } else {
                        tessellate_part(p, &TessParams::for_part(p))
                    };
                    let v = t.signed_volume();
                    let d = p.bounds().map_or(1.0, |(a, b)| (b - a).length());
                    t.weld(1e-6 * d);
                    if std::env::var_os("FACES").is_some() {
                        for (i, f) in p.faces.iter().enumerate() {
                            if let Err(why) =
                                nurbix_brep::try_tessellate_face(f, &TessParams::for_part(p))
                            {
                                if let nurbix_brep::Surface::Nurbs(n) = &f.surface {
                                    let ((u0, u1), (v0, v1)) = (n.domain_u(), n.domain_v());
                                    let spread = |v: f64| {
                                        let a = n.point_at(u0, v);
                                        (1..=8)
                                            .map(|i| {
                                                (n.point_at(u0 + (u1 - u0) * i as f64 / 8.0, v) - a)
                                                    .length()
                                            })
                                            .fold(0.0f64, f64::max)
                                    };
                                    println!(
                                        "    rows: spread at v0 {:.3e}, at v1 {:.3e}; size {:.3}",
                                        spread(v0),
                                        spread(v1),
                                        (n.point_at(u0, v0) - n.point_at(u1, v1)).length()
                                    );
                                }
                                let kind = match &f.surface {
                                    nurbix_brep::Surface::Nurbs(n) => format!(
                                        "nurbs closed {:?} deg {:?}",
                                        n.closed(),
                                        n.inner().degrees()
                                    ),
                                    nurbix_brep::Surface::Revolution { .. } => "revolution".into(),
                                    nurbix_brep::Surface::Extrusion { .. } => "extrusion".into(),
                                    s => format!("{:?}", std::mem::discriminant(s)),
                                };
                                println!(
                                    "    uv loops (points, wu, wv) {:?} periods {:?} {:?}",
                                    nurbix_brep::diagnose_loops(
                                        f,
                                        TessParams::for_part(p).deflection
                                    ),
                                    f.surface.period_u(),
                                    f.surface.period_v()
                                );
                                for l in &f.loops {
                                    let du: Vec<String> = l
                                        .coedges
                                        .iter()
                                        .map(|c| {
                                            let e = &c.edge;
                                            let mut pts = e.polyline(0.05);
                                            if !c.forward {
                                                pts.reverse();
                                            }
                                            let mut prev: Option<(f64, f64)> = None;
                                            let mut sum = 0.0;
                                            for q in &pts {
                                                let uv = f.surface.inverse(*q, prev);
                                                if let Some(pv) = prev {
                                                    sum += uv.0 - pv.0;
                                                }
                                                prev = Some(uv);
                                            }
                                            format!("{:.2}", sum)
                                        })
                                        .collect();
                                    println!("    coedge du {du:?}");
                                }
                                if let nurbix_brep::Surface::Revolution {
                                    curve,
                                    origin,
                                    axis,
                                } = &f.surface
                                {
                                    let (t0, t1) = match &**curve {
                                        nurbix_brep::Curve::Nurbs(n) => n.domain(),
                                        _ => (0.0, 1.0),
                                    };
                                    let v = 0.5 * (t0 + t1);
                                    for u in [0.0, 1.0, 2.0] {
                                        let q = f.surface.point(u, v);
                                        println!("    rev: axis {axis:?} origin {origin:?} curve range ({t0}, {t1}); point({u}, {v}) = {q:?} -> inverse {:?}", f.surface.inverse(q, None));
                                    }
                                }
                                println!(
                                    "    failing face {i} ({why}): {kind}, loops {:?}",
                                    f.loops
                                        .iter()
                                        .map(|l| l
                                            .coedges
                                            .iter()
                                            .map(|c| {
                                                let e = &c.edge;
                                                format!(
                                                    "{}{}",
                                                    match e.curve {
                                                        nurbix_brep::Curve::Line { .. } => "L",
                                                        nurbix_brep::Curve::Circle { .. } => "C",
                                                        nurbix_brep::Curve::Nurbs(_) => "N",
                                                        _ => "?",
                                                    },
                                                    if (e.start - e.end).length() < 1e-9 {
                                                        "o"
                                                    } else {
                                                        ""
                                                    }
                                                )
                                            })
                                            .collect::<Vec<_>>())
                                        .collect::<Vec<_>>()
                                );
                            }
                        }
                    }
                    if let Ok(fi) = std::env::var("UVS").map(|v| v.parse::<usize>().unwrap()) {
                        if let Some(f) = p.faces.get(fi) {
                            for (li, l) in f.loops.iter().enumerate() {
                                let mut prev = None;
                                for q in l.polyline(TessParams::for_part(p).deflection) {
                                    let uv = f.surface.inverse(q, prev);
                                    prev = Some(uv);
                                    let back = (f.surface.point(uv.0, uv.1) - q).length();
                                    println!("    face {fi} loop {li}: {q:.4?} uv ({:.12}, {:.12}) miss {back:.1e}", uv.0, uv.1);
                                }
                            }
                        }
                    }
                    if std::env::var_os("OPEN").is_some() {
                        let (mut m, tags, _) =
                            nurbix_brep::tessellate_part_tagged(p, &TessParams::for_part(p));
                        let d = p.bounds().map_or(1.0, |(a, b)| (b - a).length());
                        let mut tags = tags;
                        nurbix_mesh::repair::conform(&mut m, &mut tags, 1e-6 * d);
                        let mut dir = std::collections::HashMap::new();
                        for (t, tri) in m.triangles.iter().enumerate() {
                            for k in 0..3 {
                                dir.entry((tri[k], tri[(k + 1) % 3]))
                                    .or_insert_with(Vec::new)
                                    .push(tags[t]);
                            }
                        }
                        let mut lone: std::collections::BTreeMap<u32, usize> = Default::default();
                        for ((a, b), fs) in &dir {
                            if !dir.contains_key(&(*b, *a)) && std::env::var_os("OPENAT").is_some()
                            {
                                println!(
                                    "    open {:?} -> {:?} faces {fs:?}",
                                    m.vertices[*a as usize], m.vertices[*b as usize]
                                );
                            }
                            if !dir.contains_key(&(*b, *a)) {
                                for f in fs {
                                    *lone.entry(*f).or_default() += 1;
                                }
                            }
                        }
                        let kinds: Vec<String> = lone
                            .iter()
                            .map(|(f, n)| {
                                format!(
                                    "{f}:{}x{n}",
                                    match &p.faces[*f as usize].surface {
                                        nurbix_brep::Surface::Nurbs(_) => "nurbs",
                                        nurbix_brep::Surface::Plane(_) => "plane",
                                        nurbix_brep::Surface::Cylinder { .. } => "cyl",
                                        nurbix_brep::Surface::Torus { .. } => "torus",
                                        nurbix_brep::Surface::Sphere { .. } => "sphere",
                                        nurbix_brep::Surface::Cone { .. } => "cone",
                                        nurbix_brep::Surface::Revolution { .. } => "rev",
                                        nurbix_brep::Surface::Extrusion { .. } => "extr",
                                        _ => "?",
                                    }
                                )
                            })
                            .collect();
                        let mut uses: std::collections::HashMap<
                            *const nurbix_brep::topo::Edge,
                            usize,
                        > = Default::default();
                        for c in p
                            .faces
                            .iter()
                            .flat_map(|f| &f.loops)
                            .flat_map(|l| &l.coedges)
                        {
                            *uses.entry(std::sync::Arc::as_ptr(&c.edge)).or_default() += 1;
                        }
                        println!(
                            "    B-Rep edges {}, used once {}",
                            uses.len(),
                            uses.values().filter(|n| **n == 1).count()
                        );
                        for (i, f) in p.faces.iter().enumerate() {
                            let miss = f
                                .loops
                                .iter()
                                .flat_map(|l| l.polyline(0.05))
                                .map(|q| {
                                    let (u, v) = f.surface.inverse(q, None);
                                    (f.surface.point(u, v) - q).length()
                                })
                                .fold(0.0f64, f64::max);
                            if miss > 1e-4 * d {
                                println!(
                                    "    face {i}: edge points off its surface by up to {miss:.3e}"
                                );
                                if let nurbix_brep::Surface::Nurbs(n) = &f.surface {
                                    let ((u0, u1), (v0, v1)) = (n.domain_u(), n.domain_v());
                                    let m = |q: &nurbix_nurbs::Vec3| {
                                        let (u, v) = f.surface.inverse(*q, None);
                                        (f.surface.point(u, v) - *q).length()
                                    };
                                    let worst = f
                                        .loops
                                        .iter()
                                        .flat_map(|l| l.polyline(0.05))
                                        .max_by(|a, b| m(a).total_cmp(&m(b)))
                                        .unwrap();
                                    let mut best = f64::MAX;
                                    for ii in 0..=2000 {
                                        for jj in 0..=20 {
                                            let q = n.point_at(
                                                u0 + (u1 - u0) * ii as f64 / 2000.0,
                                                v0 + (v1 - v0) * jj as f64 / 20.0,
                                            );
                                            best = best.min((q - worst).length());
                                        }
                                    }
                                    println!(
                                        "      worst point {worst:.3?}: brute force {best:.3e}; degrees {:?}, knots u {}",
                                        n.inner().degrees(),
                                        n.inner().knots_u().len()
                                    );
                                }
                            }
                        }
                        if let Ok(fi) = std::env::var("FACE").map(|v| v.parse::<usize>().unwrap()) {
                            if let Some(f) = p.faces.get(fi) {
                                println!(
                                    "    face {fi}: periods {:?} {:?}, uv loops {:?}, loops {:?}",
                                    f.surface.period_u(),
                                    f.surface.period_v(),
                                    nurbix_brep::diagnose_loops(
                                        f,
                                        TessParams::for_part(p).deflection
                                    ),
                                    f.loops
                                        .iter()
                                        .map(|l| l
                                            .coedges
                                            .iter()
                                            .map(|c| format!(
                                                "{:p}{}",
                                                std::sync::Arc::as_ptr(&c.edge),
                                                if c.forward { "+" } else { "-" }
                                            ))
                                            .collect::<Vec<_>>())
                                        .collect::<Vec<_>>()
                                );
                            }
                        }
                        println!(
                            "    open by face: {}",
                            kinds.join(" ").chars().take(120).collect::<String>()
                        );
                    }
                    println!("  part '{name}' layer {layer:?} color {:?}: {} faces, failed {}, closed {}, volume {v:.3}, size {d:.3}", o.color, p.faces.len(), rep.failed_faces, t.is_watertight());
                }
            }
            Err(e) => println!("{path}: error {e}"),
        }
    }
}
