use super::*;

/// The public sample files named by `NURBIX_XT_SAMPLES` (a folder), read.
#[test]
fn sample_files_read_whole() {
    let Some(dirs) = std::env::var_os("NURBIX_XT_SAMPLES") else {
        return;
    };
    let mut paths: Vec<_> = std::env::split_paths(&dirs)
        .flat_map(|d| std::fs::read_dir(d).unwrap())
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().is_some_and(|e| e == "x_t"))
        .collect();
    paths.sort();
    let mut failed = 0;
    for p in &paths {
        let data = std::fs::read(p).unwrap();
        match parse(&data) {
            Ok((nodes, h)) => eprintln!("{}: {} {} nodes", p.display(), h.schema, nodes.map.len()),
            Err(e) => {
                failed += 1;
                eprintln!("{}: FAILED {e}", p.display())
            }
        }
    }
    assert_eq!(failed, 0);
}

fn volume(m: &nurbix_mesh::TriMesh) -> f64 {
    m.triangles
        .iter()
        .map(|t| {
            let [a, b, c] = t.map(|i| m.vertices[i as usize]);
            a.dot(b.cross(c)) / 6.0
        })
        .sum()
}

/// The sample files' solids: built, tessellated, closed or not, their volumes.
#[test]
fn sample_solids_build() {
    let Some(dirs) = std::env::var_os("NURBIX_XT_SAMPLES") else {
        return;
    };
    let mut paths: Vec<_> = std::env::split_paths(&dirs)
        .flat_map(|d| std::fs::read_dir(d).unwrap())
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().is_some_and(|e| e == "x_t"))
        .collect();
    paths.sort();
    let params = nurbix_brep::TessParams {
        deflection: 0.02,
        max_angle: 0.2,
        refine: true,
    };
    for p in &paths {
        let data = std::fs::read(p).unwrap();
        let name = p.file_name().unwrap().to_string_lossy().into_owned();
        match read_xt(&data) {
            Ok(m) => {
                let mut faces = 0;
                let mut failed = 0;
                let mut vol = 0.0;
                let mut open = 0;
                for part in &m.bodies() {
                    let (mut mesh, rep) = nurbix_brep::tessellate_part(&part.part, &params);
                    faces += rep.faces;
                    failed += rep.failed_faces;
                    mesh.weld(1e-4);
                    if !mesh.is_watertight() {
                        open += 1;
                    }
                    vol += volume(&mesh);
                }
                eprintln!(
                    "{name}: {} parts, {faces} faces ({failed} failed), {open} open, volume {vol:.3} mm3; {}",
                    m.parts.len(),
                    m.notes.join("; ")
                );
            }
            Err(e) => eprintln!("{name}: FAILED {e}"),
        }
    }
}

/// The faces a sample's solids fail to tessellate: their surfaces and how far their vertices lie
/// from them (`NURBIX_XT_FILE` names the file).
#[test]
fn failed_faces_of_a_sample() {
    let Some(path) = std::env::var_os("NURBIX_XT_FILE") else {
        return;
    };
    let m = read_xt(&std::fs::read(path).unwrap()).unwrap();
    let params = nurbix_brep::TessParams {
        deflection: 0.02,
        max_angle: 0.2,
        refine: true,
    };
    for part in &m.bodies() {
        let (_, rep) = nurbix_brep::tessellate_part(&part.part, &params);
        for (fi, why) in rep.failures.iter().take(4) {
            let f = &part.part.faces[*fi];
            eprintln!(
                "face {fi}: {why}; same_sense {}; {:?}",
                f.same_sense, f.surface
            );
            for l in &f.loops {
                for c in &l.coedges {
                    let p = c.edge.start;
                    let (u, v) = f.surface.inverse(p, None);
                    eprintln!(
                        "  vertex {p:?} at ({u:.4}, {v:.4}) off by {:.2e}; curve {:?}",
                        (f.surface.point(u, v) - p).length(),
                        std::mem::discriminant(&c.edge.curve)
                    );
                }
            }
        }
    }
}

/// Every face's vertices against its surface, and where the welded mesh is open
/// (`NURBIX_XT_FILE`).
#[test]
fn vertices_and_open_edges_of_a_sample() {
    let Some(path) = std::env::var_os("NURBIX_XT_FILE") else {
        return;
    };
    let m = read_xt(&std::fs::read(path).unwrap()).unwrap();
    let params = nurbix_brep::TessParams {
        deflection: 0.02,
        max_angle: 0.2,
        refine: true,
    };
    for part in &m.bodies() {
        for (fi, f) in part.part.faces.iter().enumerate() {
            let worst = f
                .loops
                .iter()
                .flat_map(|l| &l.coedges)
                .map(|c| {
                    let p = c.edge.start;
                    let (u, v) = f.surface.inverse(p, None);
                    (f.surface.point(u, v) - p).length()
                })
                .fold(0.0f64, f64::max);
            if worst > 1e-3 {
                eprintln!(
                    "{}: face {fi} vertices off its surface by {worst:.3e}: {:?}",
                    part.name,
                    std::mem::discriminant(&f.surface)
                );
            }
        }
        let (mut mesh, _) = nurbix_brep::tessellate_part(&part.part, &params);
        mesh.weld(1e-4);
        let mut count: std::collections::HashMap<(u32, u32), i32> =
            std::collections::HashMap::new();
        for t in &mesh.triangles {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                *count.entry((a.min(b), a.max(b))).or_default() += if a < b { 1 } else { -1 };
            }
        }
        let open: Vec<_> = count.iter().filter(|(_, c)| **c != 0).collect();
        if !open.is_empty() {
            let (a, _) = open[0].0;
            eprintln!(
                "{}: {} open mesh edges, e.g. at {:?}",
                part.name,
                open.len(),
                mesh.vertices[*a as usize]
            );
        }
    }
}

/// The solids of a file: per part its tessellated volume, whether it closes, and its box.
fn solids(data: &[u8], deflection: f64) -> Vec<(String, f64, bool, Vec3, Vec3)> {
    let m = read_xt(data).unwrap();
    let params = nurbix_brep::TessParams {
        deflection,
        max_angle: 0.1,
        refine: true,
    };
    m.bodies()
        .iter()
        .map(|p| {
            let (mut mesh, rep) = nurbix_brep::tessellate_part(&p.part, &params);
            assert_eq!(rep.failed_faces, 0, "{}: {:?}", p.name, rep.failures);
            mesh.weld(1e-6);
            let (lo, hi) = p.part.bounds().unwrap();
            (p.name.clone(), volume(&mesh), mesh.is_watertight(), lo, hi)
        })
        .collect()
}

use nurbix_nurbs::Vec3;

const NUT: &[u8] = include_bytes!("../tests/data/nist_nut.x_t");
const RING: &[u8] = include_bytes!("../tests/data/nist_ring.x_t");
const LONGBAR: &[u8] = include_bytes!("../tests/data/ansys_longbar.x_t");
const SPHERE: &[u8] = include_bytes!("../tests/data/scorec_sphere.x_t");

#[test]
fn a_v9_file_reads_as_its_solids() {
    // a nut: an annulus 25.4 long, radii 25.4 and 12.7 (XT metres, read as millimetres)
    let nut = solids(NUT, 0.001);
    assert_eq!(nut.len(), 1);
    let (_, v, closed, lo, hi) = &nut[0];
    let want = std::f64::consts::PI * (25.4f64.powi(2) - 12.7f64.powi(2)) * 25.4;
    assert!(*closed && (v - want).abs() < 2e-4 * want, "{v} vs {want}");
    let size = *hi - *lo;
    assert!(
        (size.x - 25.4).abs() < 1e-9 && (size.y - 50.8).abs() < 1e-9,
        "{size:?}"
    );
    let ring = solids(RING, 0.001);
    assert!(
        ring.len() == 1 && ring[0].2 && (ring[0].1 - 439.7).abs() < 0.5,
        "{ring:?}"
    );
    assert_eq!(read_xt(RING).unwrap().parts[0].part.faces.len(), 12);
}

#[test]
fn an_assembly_places_its_bodies_by_their_transforms() {
    // four 2 m square bars of 2, 5, 10 and 3 m stacked end to end (V10), named
    let mut bars = solids(LONGBAR, 0.1);
    bars.sort_by(|a, b| a.3.z.total_cmp(&b.3.z));
    let names: Vec<&str> = bars.iter().map(|b| b.0.as_str()).collect();
    assert_eq!(names, ["Part1", "Part2", "Part3", "Part4"]);
    let mut z = 0.0;
    for (b, length) in bars.iter().zip([2000.0, 5000.0, 10000.0, 3000.0]) {
        let (_, v, closed, lo, hi) = b;
        assert!(*closed);
        assert!(
            (lo.z - z).abs() < 1e-6 && (hi.z - lo.z - length).abs() < 1e-6,
            "{b:?}"
        );
        assert!((hi.x - lo.x - 2000.0).abs() < 1e-6 && (hi.y - lo.y - 2000.0).abs() < 1e-6);
        assert!((v - 4e6 * length).abs() < 1e-6 * v);
        z += length;
    }
    // each is a part in the assembly, moved there
    let m = read_xt(LONGBAR).unwrap();
    let tree = m.tree.unwrap();
    let top = &tree.products[tree.roots[0]];
    assert!(top.parts.is_empty() && top.kids.len() == 4);
    assert_eq!(tree.products[top.kids[0].product].name, "Part4");
    assert!((top.kids[0].xform.t.z - 17000.0).abs() < 1e-6);
    // (a part alone is no assembly)
    assert!(read_xt(NUT).unwrap().tree.is_none());
}

#[test]
fn an_embedded_schema_and_user_fields_are_followed() {
    // V26 with its layouts as edits of the base and a user field after every node: a ball
    // of radius 0.5 cut by the plane z = 0.3, the part below kept
    let (nodes, h) = parse(SPHERE).unwrap();
    assert!(h.embedded && h.user_field == 1 && h.number == 26105);
    assert_eq!(nodes.map.len(), 50);
    let s = solids(SPHERE, 0.0005);
    let r: f64 = 0.5;
    let cap = std::f64::consts::PI * 0.2f64.powi(2) * (3.0 * r - 0.2) / 3.0;
    let want = 4.0 / 3.0 * std::f64::consts::PI * r.powi(3) - cap;
    assert!(
        s.len() == 1 && s[0].2 && (s[0].1 - want).abs() < 5e-3 * want,
        "{s:?} vs {want}"
    );
}

#[test]
fn damaged_files_are_refused_without_panicking() {
    for data in [NUT, SPHERE, LONGBAR] {
        let n = data.len();
        for cut in (0..n).step_by((n / 97).max(1)) {
            let _ = read_xt(&data[..cut]);
        }
        // a byte changed here and there
        let mut bad = data.to_vec();
        for k in (n / 3..n).step_by(211) {
            bad[k] = b"9 ?T+-"[k % 6];
            let _ = read_xt(&bad);
        }
    }
    assert!(read_xt(b"not a part")
        .unwrap_err()
        .contains("not a Parasolid"));
    let binary = b"**ABC\n**END_OF_HEADER*****\nPS\x00\x00";
    assert!(read_xt(binary).is_err());
    let n = PLATE.len();
    for cut in (0..n).step_by((n / 97).max(1)) {
        let _ = read_xt(&PLATE[..cut]);
    }
    let mut bad = PLATE.to_vec();
    for k in (40..n).step_by(173) {
        bad[k] ^= 0x5a;
        let _ = read_xt(&bad);
        bad[k] ^= 0x5a;
    }
    // a big pointer index (two shorts) whose first is the most negative
    let mut big = PLATE[..200].to_vec();
    big.extend_from_slice(&[0x80, 0x00, 0x7f, 0xff]);
    let _ = read_xt(&big);
}

const PLATE: &[u8] = include_bytes!("../tests/data/nist_mtc_plate.x_b");
const MTC_NUT: &[u8] = include_bytes!("../tests/data/nist_mtc_nut.x_b");

#[test]
fn neutral_binary_files_read_as_their_solids() {
    // two parts of the NIST JT 10.5 assembly as its XT B-Rep segments hold them: neutral
    // binary with an embedded schema (SCH_..._31100_13006), no text header
    let plate = solids(PLATE, 0.01);
    assert_eq!(plate.len(), 1);
    let (_, v, closed, lo, hi) = &plate[0];
    let size = *hi - *lo;
    // holes tessellated by chords: the volume within 0.2 % of the app's own measure
    assert!(*closed && (v / 17040.02 - 1.0).abs() < 2e-3, "{v}");
    assert!(
        (size.x - 81.0).abs() < 1e-6
            && (size.y - 68.2).abs() < 1e-6
            && (size.z - 3.175).abs() < 1e-6,
        "{size:?}"
    );
    assert_eq!(read_xt(PLATE).unwrap().parts[0].part.faces.len(), 35);
    // a hex nut with B-spline faces
    let nut = solids(MTC_NUT, 0.002);
    assert!(
        nut.len() == 1 && nut[0].2 && (nut[0].1 / 102.548 - 1.0).abs() < 5e-3,
        "{nut:?}"
    );
    let m = read_xt(MTC_NUT).unwrap();
    assert!(m.parts[0]
        .part
        .faces
        .iter()
        .any(|f| matches!(f.surface, nurbix_brep::Surface::Nurbs(_))));
    // the same data after a text header (a .x_b file)
    let mut file = b"**ABCDEFGHIJ**\n**PART1;\n**END_OF_HEADER*****\n".to_vec();
    file.extend_from_slice(PLATE);
    assert_eq!(read_xt(&file).unwrap().parts[0].part.faces.len(), 35);
}
