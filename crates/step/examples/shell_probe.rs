//! `shell_probe file.step part thickness [open faces...]` — shell one part with an absolute
//! wall and report the outcome (closedness, volumes, time). With `ANALYZE` set, the faces
//! whose triangles leave edges open (or shared by more than two) are listed. `TRIM`, `LOOSE`
//! and `ERODE` try that one way alone; a negative thickness is a part of the diagonal.
use nurbix_brep::{
    shell_body, shell_erode, shell_one_way, tessellate_part, tessellate_part_tagged, Curve, Part,
    Surface, TessParams,
};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let idx: usize = a[2].parse().unwrap();
    let mut t: f64 = a[3].parse().unwrap();
    let open: Vec<usize> = a[4..].iter().filter_map(|s| s.parse().ok()).collect();
    let part = &model.parts[idx];
    let (lo, hi) = part.bounds().unwrap();
    println!("bounds {lo:?} .. {hi:?}, diag {:.3}", (hi - lo).length());
    if t < 0.0 {
        t *= -(hi - lo).length();
    }
    if std::env::var_os("ANALYZE_ONLY").is_some() {
        // the file holds a saved result: the first `t` faces are the solid's own
        let solid = Part {
            faces: part.faces[..t as usize].to_vec(),
            ..part.clone()
        };
        analyze(&solid, part);
        return;
    }
    let t0 = std::time::Instant::now();
    let erode = std::env::var_os("ERODE").is_some();
    let res = if std::env::var_os("NOSHELL").is_some() {
        Ok(part.clone())
    } else if std::env::var_os("TRIM").is_some() {
        shell_one_way(part, t, &open, false)
    } else if std::env::var_os("LOOSE").is_some() {
        shell_one_way(part, t, &open, true)
    } else if erode {
        shell_erode(part, t, &open).map_err(|e| e.to_string())
    } else {
        shell_body(part, t, &open).map_err(|e| e.to_string())
    };
    match res {
        Ok(out) => {
            let (m0, _) = tessellate_part(part, &TessParams::for_part(part));
            let (mut m1, rep) = tessellate_part(&out, &TessParams::for_part(&out));
            let v1 = m1.signed_volume();
            m1.weld(1e-5);
            println!(
                "ok: {} faces, volume {:.2} -> {:.2}, failed faces {}, watertight {} in {:.1?}",
                out.faces.len(),
                m0.signed_volume(),
                v1,
                rep.failed_faces,
                m1.is_watertight(),
                t0.elapsed()
            );
            let kinds = |f: &nurbix_brep::Face| match f.surface {
                Surface::Mesh(_) => "mesh",
                Surface::Plane(_) => "plane",
                Surface::Nurbs(_) => "nurbs",
                Surface::Offset { .. } => "offset",
                Surface::Cylinder { .. }
                | Surface::Cone { .. }
                | Surface::Sphere { .. }
                | Surface::Torus { .. } => "analytic",
                _ => "other",
            };
            let mut count: HashMap<&str, usize> = HashMap::new();
            for f in &out.faces {
                *count.entry(kinds(f)).or_default() += 1;
            }
            println!("faces by kind: {count:?}");
            for f in out
                .faces
                .iter()
                .filter(|f| matches!(f.surface, Surface::Mesh(_)))
            {
                if let Surface::Mesh(m) = &f.surface {
                    let (lo, hi) = m.points.iter().fold(
                        (
                            Vec3::new(f64::MAX, f64::MAX, f64::MAX),
                            Vec3::new(f64::MIN, f64::MIN, f64::MIN),
                        ),
                        |(a, b), p| {
                            (
                                Vec3::new(a.x.min(p.x), a.y.min(p.y), a.z.min(p.z)),
                                Vec3::new(b.x.max(p.x), b.y.max(p.y), b.z.max(p.z)),
                            )
                        },
                    );
                    let area: f64 = m
                        .tris
                        .iter()
                        .map(|t| {
                            let (a, b, c) = (
                                m.points[t[0] as usize],
                                m.points[t[1] as usize],
                                m.points[t[2] as usize],
                            );
                            (b - a).cross(c - a).length() * 0.5
                        })
                        .sum();
                    println!(
                        "mesh face: {} triangles, area {:.1}, box {:.1?} .. {:.1?}",
                        m.tris.len(),
                        area,
                        lo,
                        hi
                    );
                }
            }
            if std::env::var_os("CUT").is_some() {
                // a hole drilled through the result: CUT="x,y,r" (default: a twentieth of the
                // size, through the middle)
                let (lo, hi) = out.bounds().unwrap();
                let mid = (lo + hi) * 0.5;
                let spec: Vec<f64> = std::env::var("CUT")
                    .unwrap_or_default()
                    .split(',')
                    .filter_map(|v| v.trim().parse().ok())
                    .collect();
                let (x, y, r) = match spec[..] {
                    [x, y, r] => (x, y, r),
                    _ => (mid.x, mid.y, (hi - lo).length() * 0.025),
                };
                let depth = (hi.z - lo.z) + 10.0;
                let tool = nurbix_brep::primitives::cylinder_part(r, depth).transformed(
                    &nurbix_brep::Xform::translation(Vec3::new(x, y, lo.z - 5.0)),
                );
                let t1 = std::time::Instant::now();
                match nurbix_brep::boolean(&out, &tool, nurbix_mesh::csg::BoolOp::Subtract) {
                    Ok(cut) => {
                        let (mut m, rep) = tessellate_part(&cut, &TessParams::for_part(&cut));
                        let v = m.signed_volume();
                        let weld: f64 = std::env::var("WELD")
                            .ok()
                            .and_then(|w| w.parse().ok())
                            .unwrap_or(1e-5);
                        m.weld(weld * (hi - lo).length());
                        println!(
                            "cut: {} faces, volume {:.2}, failed faces {}, watertight {} in {:.1?}",
                            cut.faces.len(),
                            v,
                            rep.failed_faces,
                            m.is_watertight(),
                            t1.elapsed()
                        );
                        for f in &cut.faces {
                            let nurbix_brep::Surface::Mesh(ms) = &f.surface else {
                                continue;
                            };
                            let (mut zero, mut needle) = (0, 0);
                            for t in &ms.tris {
                                let [a, b, c] = t.map(|i| ms.points[i as usize]);
                                if (b - a).cross(c - a).length() <= 0.0 {
                                    zero += 1;
                                    if a == b || b == c || a == c {
                                        needle += 1;
                                    }
                                }
                            }
                            println!("  mesh face: {} triangles, {zero} of no area ({needle} with two equal corners)", ms.tris.len());
                        }
                        {
                            // as plane faces (the STEP form): closed too?
                            let flat = cut.split_mesh_faces();
                            let (mut fm, frep) =
                                tessellate_part(&flat, &TessParams::for_part(&flat));
                            fm.weld(weld * (hi - lo).length());
                            println!(
                                "cut as plane faces: {} faces, failed {}, watertight {}",
                                flat.faces.len(),
                                frep.failed_faces,
                                fm.is_watertight()
                            );
                            // plane faces that came out empty, and how thin they are
                            let tp = TessParams::for_part(&flat);
                            let mut empty = Vec::new();
                            for (fi, f) in flat.faces.iter().enumerate() {
                                if let Ok(m) = nurbix_brep::try_tessellate_face(f, &tp) {
                                    if m.triangles.is_empty() {
                                        let pts: Vec<Vec3> = f.loops[0]
                                            .coedges
                                            .iter()
                                            .map(|ce| {
                                                if ce.forward {
                                                    ce.edge.start
                                                } else {
                                                    ce.edge.end
                                                }
                                            })
                                            .collect();
                                        let longest = (0..pts.len())
                                            .map(|k| (pts[(k + 1) % pts.len()] - pts[k]).length())
                                            .fold(0.0, f64::max);
                                        let area = if pts.len() == 3 {
                                            (pts[1] - pts[0]).cross(pts[2] - pts[0]).length() * 0.5
                                        } else {
                                            f64::NAN
                                        };
                                        empty.push((fi, pts.len(), longest, area));
                                    }
                                }
                            }
                            println!(
                                "  empty plane faces {}: {:?}",
                                empty.len(),
                                empty.iter().take(6).map(|(f, n, l, a)| format!("face {f}: {n} corners, longest {l:.3e}, area {a:.3e}, height {:.3e}", 2.0 * a / l)).collect::<Vec<_>>()
                            );
                            if let Ok(path) = std::env::var("SAVE_CUT") {
                                std::fs::write(
                                    path,
                                    nurbix_step::write_step(std::slice::from_ref(&cut), "cut"),
                                )
                                .unwrap();
                            }
                        }
                        if std::env::var_os("ANALYZE").is_some() {
                            analyze(&out, &cut);
                            // faces of triangles: edges used more than twice, corners nearly
                            // on one another
                            for (fi, f) in cut.faces.iter().enumerate() {
                                let nurbix_brep::Surface::Mesh(ms) = &f.surface else {
                                    continue;
                                };
                                let mut uses: HashMap<(u32, u32), u32> = HashMap::new();
                                for t in &ms.tris {
                                    for k in 0..3 {
                                        let (a, b) =
                                            (t[k].min(t[(k + 1) % 3]), t[k].max(t[(k + 1) % 3]));
                                        *uses.entry((a, b)).or_default() += 1;
                                    }
                                }
                                let over = uses.values().filter(|&&c| c > 2).count();
                                let mut close = 0;
                                let tol = 1e-6 * (hi - lo).length();
                                let n = ms.points.len();
                                for i in 0..n {
                                    for j in i + 1..n {
                                        if (ms.points[i] - ms.points[j]).length() < tol {
                                            close += 1;
                                            if close <= 3 {
                                                println!("  face {fi}: corners {i} and {j} {:.3e} apart at {:.4?}", (ms.points[i] - ms.points[j]).length(), ms.points[i]);
                                            }
                                        }
                                    }
                                }
                                println!("  face {fi} (triangles {}): {over} edges used 3+ times, {close} corner pairs closer than {tol:.1e}", ms.tris.len());
                            }
                        }
                    }
                    Err(e) => println!("cut refused: {e:?} in {:.1?}", t1.elapsed()),
                }
            }
            if let Ok(path) = std::env::var("SAVE") {
                std::fs::write(
                    path,
                    nurbix_step::write_step(std::slice::from_ref(&out), "shell"),
                )
                .unwrap();
            }
            if std::env::var_os("ANALYZE").is_some() {
                analyze(part, &out);
            }
        }
        Err(e) => println!("refused: {e} in {:.1?}", t0.elapsed()),
    }
}

fn analyze(part: &Part, out: &Part) {
    let diag = {
        let (lo, hi) = out.bounds().unwrap();
        (hi - lo).length()
    };
    let fine = TessParams::for_part(out);
    let params = TessParams {
        deflection: fine.deflection * 2.0,
        max_angle: fine.max_angle.max(0.3),
        refine: false,
    };
    let (mut m, tags, _) = tessellate_part_tagged(out, &params);
    // weld like TriMesh::weld, keeping the face of every surviving triangle
    let tol = diag
        * std::env::var("WELD")
            .ok()
            .and_then(|w| w.parse::<f64>().ok())
            .unwrap_or(1e-5);
    let mut grid: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();
    let mut verts: Vec<Vec3> = Vec::new();
    let remap: Vec<u32> = m
        .vertices
        .iter()
        .map(|&v| {
            let c = |x: f64| (x / tol).floor() as i64;
            let (cx, cy, cz) = (c(v.x), c(v.y), c(v.z));
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if let Some(list) = grid.get(&(cx + dx, cy + dy, cz + dz)) {
                            if let Some(&i) = list
                                .iter()
                                .find(|&&i| (verts[i as usize] - v).length() <= tol)
                            {
                                return i;
                            }
                        }
                    }
                }
            }
            verts.push(v);
            let i = (verts.len() - 1) as u32;
            grid.entry((cx, cy, cz)).or_default().push(i);
            i
        })
        .collect();
    let (tris, tags): (Vec<[u32; 3]>, Vec<u32>) = m
        .triangles
        .iter()
        .map(|t| t.map(|i| remap[i as usize]))
        .zip(tags)
        .filter(|(t, _)| t[0] != t[1] && t[1] != t[2] && t[0] != t[2])
        .unzip();
    m.vertices = verts;
    m.triangles = tris;
    let mut tags = tags;
    if std::env::var_os("NO_FINS").is_some() {
        // a triangle and its mirror image (same corners, opposite turn) cancel out
        let mut seen: HashMap<[u32; 3], Vec<usize>> = HashMap::new();
        for (i, t3) in m.triangles.iter().enumerate() {
            let mut s = *t3;
            s.sort();
            seen.entry(s).or_default().push(i);
        }
        let mut drop = vec![false; m.triangles.len()];
        let mut pairs = 0;
        for list in seen.values() {
            if list.len() == 2 {
                drop[list[0]] = true;
                drop[list[1]] = true;
                pairs += 1;
            }
        }
        println!("{pairs} fin pairs removed");
        let (t, g): (Vec<[u32; 3]>, Vec<u32>) = m
            .triangles
            .iter()
            .zip(&tags)
            .zip(&drop)
            .filter(|(_, &d)| !d)
            .map(|((t, g), _)| (*t, *g))
            .unzip();
        m.triangles = t;
        tags = g;
    }
    let key = |a: u32, b: u32| if a < b { (a, b) } else { (b, a) };
    let mut uses: HashMap<(u32, u32), Vec<u32>> = HashMap::new();
    for (t3, &f) in m.triangles.iter().zip(&tags) {
        for k in 0..3 {
            uses.entry(key(t3[k], t3[(k + 1) % 3])).or_default().push(f);
        }
    }
    let mut per_face: HashMap<u32, (usize, usize)> = HashMap::new();
    let mut pairs: HashMap<(u32, u32), usize> = HashMap::new();
    for (ek, fs) in &uses {
        if fs.len() == 2 {
            continue;
        }
        for &f in fs {
            let e = per_face.entry(f).or_default();
            if fs.len() == 1 {
                e.0 += 1;
            } else {
                e.1 += 1;
            }
        }
        if fs.len() > 2 {
            let mut s = fs.clone();
            s.sort();
            s.dedup();
            if s.len() >= 2 {
                *pairs.entry((s[0], s[1])).or_default() += 1;
            }
            if std::env::var("SHOW_PAIR")
                .is_ok_and(|w| w == format!("{},{}", s[0], s.get(1).copied().unwrap_or(0)))
            {
                println!(
                    "  over-used edge of {s:?} (uses {fs:?}): {:.4?} - {:.4?}",
                    m.vertices[ek.0 as usize], m.vertices[ek.1 as usize]
                );
            }
        }
    }
    // B-Rep topology: every edge used twice, once each way
    {
        let mut uses: HashMap<*const nurbix_brep::Edge, (usize, i32, Vec<usize>)> = HashMap::new();
        for (fi, f) in out.faces.iter().enumerate() {
            for l in &f.loops {
                for ce in &l.coedges {
                    let u = uses.entry(std::sync::Arc::as_ptr(&ce.edge)).or_default();
                    u.0 += 1;
                    u.1 += if ce.forward == f.same_sense { 1 } else { -1 };
                    u.2.push(fi);
                }
            }
        }
        let mut hist: HashMap<(usize, i32), usize> = HashMap::new();
        for (n, dir, _) in uses.values() {
            *hist.entry((*n, *dir)).or_default() += 1;
        }
        println!("edge uses (count, net direction): {hist:?}");
        let mut shown = 0;
        for (e, (n, dir, fs)) in &uses {
            if *n != 2 && shown < 12 {
                shown += 1;
                let e = unsafe { &**e };
                println!(
                    "  edge used {n} times (net {dir}) by faces {fs:?}: {:.4?} -> {:.4?}, length {:.4}",
                    e.start,
                    e.end,
                    e.polyline(diag * 1e-4).windows(2).map(|w| (w[1] - w[0]).length()).sum::<f64>()
                );
            }
        }
    }
    if let Ok(list) = std::env::var("SKIP_FACES") {
        // bad edges that no face of the list touches
        let skip: std::collections::HashSet<u32> =
            list.split(',').filter_map(|s| s.parse().ok()).collect();
        let (mut open, mut over) = (0, 0);
        for fs in uses.values() {
            if fs.len() == 2 || fs.iter().any(|f| skip.contains(f)) {
                continue;
            }
            if fs.len() == 1 {
                open += 1;
            } else {
                over += 1;
            }
        }
        println!("bad edges away from the listed faces: {open} open, {over} over");
    }
    if let Ok(path) = std::env::var("BAD_EDGES") {
        let text: String = uses
            .iter()
            .filter(|(_, f)| f.len() != 2)
            .map(|(k, f)| {
                let (a, b) = (m.vertices[k.0 as usize], m.vertices[k.1 as usize]);
                format!(
                    "{} {} {} {} {} {} {}\n",
                    f.len(),
                    a.x,
                    a.y,
                    a.z,
                    b.x,
                    b.y,
                    b.z
                )
            })
            .collect();
        std::fs::write(path, text).unwrap();
    }
    println!(
        "bad edges: {} open, {} over",
        uses.values().filter(|f| f.len() == 1).count(),
        uses.values().filter(|f| f.len() > 2).count()
    );
    {
        // open edges grouped into connected holes
        let skip: std::collections::HashSet<u32> = std::env::var("SKIP_FACES")
            .map(|l| l.split(',').filter_map(|s| s.parse().ok()).collect())
            .unwrap_or_default();
        let open: Vec<(u32, u32)> = uses
            .iter()
            .filter(|(_, f)| f.len() == 1 && !skip.contains(&f[0]))
            .map(|(k, _)| *k)
            .collect();
        let mut parent: HashMap<u32, u32> = HashMap::new();
        fn find(p: &mut HashMap<u32, u32>, x: u32) -> u32 {
            let mut r = x;
            while let Some(&q) = p.get(&r) {
                if q == r {
                    break;
                }
                r = q;
            }
            p.insert(x, r);
            r
        }
        for &(a, b) in &open {
            parent.entry(a).or_insert(a);
            parent.entry(b).or_insert(b);
            let (ra, rb) = (find(&mut parent, a), find(&mut parent, b));
            if ra != rb {
                parent.insert(ra, rb);
            }
        }
        let mut groups: HashMap<u32, Vec<(u32, u32)>> = HashMap::new();
        for &(a, b) in &open {
            let r = find(&mut parent, a);
            groups.entry(r).or_default().push((a, b));
        }
        let mut gl: Vec<Vec<(u32, u32)>> = groups.into_values().collect();
        gl.sort_by_key(|g| std::cmp::Reverse(g.len()));
        println!(
            "{} holes; sizes {:?}",
            gl.len(),
            gl.iter().map(|g| g.len()).take(30).collect::<Vec<_>>()
        );
        for g in gl.iter().take(15) {
            let pts: Vec<Vec3> = g
                .iter()
                .flat_map(|&(a, b)| [m.vertices[a as usize], m.vertices[b as usize]])
                .collect();
            let lo = pts
                .iter()
                .fold(Vec3::new(f64::MAX, f64::MAX, f64::MAX), |a, &b| {
                    Vec3::new(a.x.min(b.x), a.y.min(b.y), a.z.min(b.z))
                });
            let hi = pts
                .iter()
                .fold(Vec3::new(f64::MIN, f64::MIN, f64::MIN), |a, &b| {
                    Vec3::new(a.x.max(b.x), a.y.max(b.y), a.z.max(b.z))
                });
            let mut fs: Vec<u32> = g.iter().map(|k| uses[k][0]).collect();
            fs.sort();
            fs.dedup();
            println!(
                "  hole of {} edges, box {:.3?} .. {:.3?} (size {:.3}), faces {:?}",
                g.len(),
                [lo.x, lo.y, lo.z],
                [hi.x, hi.y, hi.z],
                (hi - lo).length(),
                fs
            );
        }
    }
    let mut list: Vec<(u32, (usize, usize))> = per_face.into_iter().collect();
    list.sort_by_key(|(f, (o, x))| (std::cmp::Reverse(o + x), *f));
    println!(
        "{} faces with bad edges ({} solid faces before the cavity)",
        list.len(),
        part.faces.len()
    );
    for (f, (o, x)) in list.iter().take(25) {
        let face = &out.faces[*f as usize];
        let kind = match &face.surface {
            Surface::Plane(_) => "plane",
            Surface::Cylinder { .. } => "cylinder",
            Surface::Cone { .. } => "cone",
            Surface::Sphere { .. } => "sphere",
            Surface::Torus { .. } => "torus",
            Surface::Nurbs(_) => "nurbs",
            Surface::Offset { .. } => "offset",
            _ => "swept",
        };
        let edges: Vec<String> = face
            .loops
            .iter()
            .map(|l| {
                l.coedges
                    .iter()
                    .map(|ce| match &ce.edge.curve {
                        Curve::Line { .. } => "L".to_string(),
                        Curve::Circle { .. } => "C".to_string(),
                        Curve::Polyline(p) => format!("P{}", p.len()),
                        _ => "O".to_string(),
                    })
                    .collect::<Vec<_>>()
                    .join(",")
            })
            .collect();
        let pts: Vec<_> = face
            .loops
            .iter()
            .flat_map(|l| l.polyline(diag * 1e-3))
            .collect();
        let c = pts.iter().fold(Vec3::ZERO, |a, &b| a + b) / pts.len() as f64;
        println!(
            "  face {f} {kind}: {o} open, {x} over, loops [{}] near {:.3?}",
            edges.join(" | "),
            [c.x, c.y, c.z]
        );
    }
    if let (Ok(which), Ok(dir)) = (std::env::var("DUMP_FACES"), std::env::var("DUMP_DIR")) {
        // loops (one line per coedge: x y z ...) and triangles (tag then corners) per face
        for f in which.split(',').filter_map(|s| s.parse::<usize>().ok()) {
            let face = &out.faces[f];
            let mut text = String::new();
            for (li, l) in face.loops.iter().enumerate() {
                for ce in &l.coedges {
                    let mut pts = ce.edge.polyline(diag * 1e-4);
                    if !ce.forward {
                        pts.reverse();
                    }
                    text += &format!("{li}");
                    for p in pts {
                        text += &format!(" {} {} {}", p.x, p.y, p.z);
                    }
                    text += "\n";
                }
            }
            std::fs::write(format!("{dir}/face{f}_loops.txt"), text).unwrap();
            // the loops in the face's own parameters
            let mut text = String::new();
            for (li, l) in face.loops.iter().enumerate() {
                let mut hint = None;
                for ce in &l.coedges {
                    let mut pts = ce.edge.polyline(diag * 1e-4);
                    if !ce.forward {
                        pts.reverse();
                    }
                    text += &format!("{li}");
                    for p in pts {
                        let uv = face.surface.inverse(p, hint);
                        hint = Some(uv);
                        let back = face.surface.point(uv.0, uv.1);
                        text += &format!(" {} {} {}", uv.0, uv.1, (back - p).length());
                    }
                    text += "\n";
                }
            }
            std::fs::write(format!("{dir}/face{f}_uv.txt"), text).unwrap();
            // the faces across every coedge
            for (li, l) in face.loops.iter().enumerate() {
                for (ci, ce) in l.coedges.iter().enumerate() {
                    let across: Vec<usize> = out
                        .faces
                        .iter()
                        .enumerate()
                        .filter(|(g, other)| {
                            *g != f
                                && other.loops.iter().any(|ol| {
                                    ol.coedges
                                        .iter()
                                        .any(|oc| std::sync::Arc::ptr_eq(&oc.edge, &ce.edge))
                                })
                        })
                        .map(|(g, _)| g)
                        .collect();
                    let pts = ce.edge.polyline(diag * 1e-4);
                    println!(
                        "  face {f} loop {li} coedge {ci}: {} points, {:.3?} -> {:.3?}, across {across:?}",
                        pts.len(),
                        pts[0],
                        pts[pts.len() - 1]
                    );
                }
            }
            let mut text = String::new();
            for (t3, &tf) in m.triangles.iter().zip(&tags) {
                if tf as usize == f {
                    let [a, b, c] = t3.map(|i| m.vertices[i as usize]);
                    text += &format!(
                        "{tf} {} {} {} {} {} {} {} {} {}\n",
                        a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z
                    );
                }
            }
            std::fs::write(format!("{dir}/face{f}_tris.txt"), text).unwrap();
            // the face on its own, before welding
            let alone = nurbix_brep::try_tessellate_face(face, &params).unwrap_or_default();
            let mut text = String::new();
            for t3 in &alone.triangles {
                let [a, b, c] = t3.map(|i| alone.vertices[i as usize]);
                text += &format!(
                    "{f} {} {} {} {} {} {} {} {} {}\n",
                    a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z
                );
            }
            std::fs::write(format!("{dir}/face{f}_alone.txt"), text).unwrap();
        }
    }
    let mut pl: Vec<_> = pairs.into_iter().collect();
    pl.sort_by_key(|(_, n)| std::cmp::Reverse(*n));
    println!(
        "face pairs sharing over-used edges: {:?}",
        &pl[..pl.len().min(15)]
    );
}
