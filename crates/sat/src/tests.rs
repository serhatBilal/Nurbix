use super::*;
use nurbix_brep::helix::helix_sweep_local;
use nurbix_brep::primitives::{box_part, cone_part, cylinder_part, sphere_part, torus_part};
use nurbix_brep::{
    tessellate_part, Curve, Face, Loop2, Part, Profile, Seg2, Surface, TessParams, Xform,
};
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// Its volume and whether its mesh closes.
fn measured(p: &Part) -> (f64, bool) {
    let mut t = TessParams::for_part(p);
    t.deflection *= 0.1;
    t.max_angle *= 0.3;
    let (mut mesh, report) = tessellate_part(p, &t);
    assert_eq!(
        report.failed_faces, 0,
        "{}: {:?}\n{p:?}",
        p.name, report.failures
    );
    let volume = mesh.signed_volume();
    mesh.weld(1e-6);
    (volume, mesh.is_watertight())
}

/// Written and read again: the same solid.
fn there_and_back(p: &Part, faces: usize) -> (String, Part) {
    let (text, report) = write_sat(std::slice::from_ref(p), "test");
    assert_eq!(report.skipped_faces, 0);
    assert_eq!(
        crate::build::check::faults(text.as_bytes()),
        [""; 0],
        "{}",
        p.name
    );
    let m = read_sat(text.as_bytes()).unwrap_or_else(|e| panic!("{e}\n{text}"));
    assert_eq!(m.parts.len(), 1, "{:?}", m.notes);
    assert!(
        !m.notes.iter().any(|n| n.contains("not read")),
        "{:?}",
        m.notes
    );
    let q = m.parts.into_iter().next().unwrap();
    assert_eq!(q.faces.len(), faces, "{}", p.name);
    let ((v, _), (w, shut)) = (measured(p), measured(&q));
    assert!((v - w).abs() < 1e-3 * v.abs(), "{}: {v} became {w}", p.name);
    assert!(shut, "{} does not close", p.name);
    (text, q)
}

/// Somewhere askew, so that nothing is by luck.
fn askew(p: &Part) -> Part {
    let axis = Vec3::new(1.0, 2.0, 3.0) / 14f64.sqrt();
    let mut x = Xform::rotation_about(axis, 0.7);
    x.t = Vec3::new(5.0, -7.0, 11.0);
    p.transformed(&x)
}

#[test]
fn plain_solids_come_back() {
    for (p, faces) in [
        (box_part(3.0, 4.0, 5.0), 6),
        (cylinder_part(2.0, 5.0), 3),
        (cone_part(3.0, 4.0), 2),
        (sphere_part(2.5), 2),
        (torus_part(5.0, 1.5), 1),
    ] {
        there_and_back(&p, faces);
        let (text, _) = there_and_back(&askew(&p), faces);
        assert!(!text.contains("spline"), "{} is a spline", p.name);
    }
}

#[test]
fn a_cylinder_is_written_without_its_seam() {
    let (text, _) = there_and_back(&cylinder_part(2.0, 5.0), 3);
    let count = |w: &str| text.lines().filter(|l| l.starts_with(w)).count();
    assert_eq!(
        (count("edge "), count("vertex "), count("loop ")),
        (2, 2, 4)
    );
    assert_eq!(count("coedge "), 4);
    // a cone has a loop round nothing at its tip
    let (text, _) = there_and_back(&cone_part(3.0, 4.0), 2);
    let count = |w: &str| text.lines().filter(|l| l.starts_with(w)).count();
    assert_eq!(
        (count("edge "), count("vertex "), count("loop ")),
        (2, 2, 3)
    );
}

#[test]
fn splines_bring_their_parameter_curves() {
    // a coil, whose flanks are screws: each goes out as a spline
    let coil = helix_sweep_local(&at(Profile::rectangle(1.0, 1.5), 4.0), 3.0, 2.5).unwrap();
    let n = coil.faces.len();
    let (text, report) = write_sat(std::slice::from_ref(&coil), "coil");
    assert!(report.splines > 0);
    let count = |w: &str| text.lines().filter(|l| l.starts_with(w)).count();
    assert!(count("pcurve ") >= 4 * report.splines);
    there_and_back(&askew(&coil), n);
}

/// `p` with its corner at the distance `r` from the axis.
fn at(p: Profile, r: f64) -> Profile {
    let go = |a: [f64; 2]| [a[0] + r, a[1]];
    let segs = p.outer.segs.iter().map(|s| match s {
        Seg2::Line { a, b } => Seg2::Line {
            a: go(*a),
            b: go(*b),
        },
        other => *other,
    });
    Profile {
        outer: Loop2 {
            segs: segs.collect(),
        },
        holes: Vec::new(),
    }
}

#[test]
fn a_void_and_two_lumps_stay_one_body() {
    let moved =
        |p: &Part, x: f64, y: f64, z: f64| p.transformed(&Xform::translation(Vec3::new(x, y, z)));
    let mut hollow = box_part(10.0, 10.0, 10.0);
    let hole = moved(&box_part(2.0, 2.0, 2.0), 4.0, 3.0, 3.0);
    hollow
        .faces
        .extend(hole.faces.iter().map(Face::turned_over));
    hollow
        .faces
        .extend(moved(&sphere_part(2.0), 30.0, 0.0, 0.0).faces);
    hollow.name = "hollow".into();
    let (text, q) = there_and_back(&hollow, hollow.faces.len());
    let count = |w: &str| text.lines().filter(|l| l.starts_with(w)).count();
    assert_eq!((count("body "), count("lump "), count("shell ")), (1, 2, 3));
    let v = 1000.0 - 8.0 + 4.0 / 3.0 * std::f64::consts::PI * 8.0;
    assert!((measured(&q).0 - v).abs() < 0.05);
}

#[test]
fn names_and_colours_stay() {
    let mut a = box_part(1.0, 2.0, 3.0);
    a.name = "Gövde {1} # @3 end".into();
    a.color = Some([0.25, 0.5, 0.75]);
    a.face_colors = vec![None; 6];
    a.face_colors[2] = Some([1.0, 0.0, 0.5]);
    let b = cylinder_part(1.0, 1.0);
    let (text, report) = write_sat(&[a.clone(), b], "two #1");
    assert_eq!(
        (report.faces, report.skipped_faces, report.splines),
        (9, 0, 0)
    );
    assert_eq!(crate::build::check::faults(text.as_bytes()), [""; 0]);
    let m = read_sat(text.as_bytes()).unwrap();
    assert_eq!(m.parts.len(), 2);
    assert_eq!(m.parts[0].name, a.name);
    assert_eq!(m.parts[0].color, a.color);
    // (the faces may come in another order)
    let painted = |p: &Part| -> Vec<(Vec3, [f32; 3])> {
        let all = p.faces.iter().zip(&p.face_colors);
        all.filter_map(|(f, c)| Some((f.loops[0].coedges[0].edge.start, (*c)?)))
            .collect()
    };
    let (was, is) = (painted(&a), painted(&m.parts[0]));
    assert_eq!((was.len(), is.len()), (1, 1));
    assert_eq!(was[0].1, is[0].1);
}

#[test]
fn sheets_and_curves_come_back() {
    let mut sheet = box_part(2.0, 3.0, 4.0);
    sheet.faces.truncate(1);
    let (text, _) = write_sat(std::slice::from_ref(&sheet), "sheet");
    assert_eq!(crate::build::check::faults(text.as_bytes()), [""; 0]);
    let m = read_sat(text.as_bytes()).unwrap();
    assert!(m.parts[0].is_sheet());
    let edges = |p: &Part| -> Vec<Arc<nurbix_brep::Edge>> {
        let all = p.faces[0].loops[0].coedges.iter();
        all.map(|c| c.edge.clone()).collect()
    };
    let wire = Part {
        name: "curves".into(),
        wires: edges(&sheet),
        ..Default::default()
    };
    let (text, _) = write_sat(std::slice::from_ref(&wire), "curves");
    assert_eq!(crate::build::check::faults(text.as_bytes()), [""; 0]);
    let m = read_sat(text.as_bytes()).unwrap();
    assert!(m.parts[0].is_wire());
    assert_eq!(m.parts[0].wires.len(), 4);
}

#[test]
fn an_edge_off_its_faces_says_by_how_much() {
    // a cylinder one of whose rims is a polygon of 24 cubics a little inside the circle
    let mut p = cylinder_part(10.0, 5.0);
    let rim = p.faces.iter().find_map(|f| match &f.surface {
        Surface::Plane(_) => Some(f.loops[0].coedges[0].edge.clone()),
        _ => None,
    });
    let rim = rim.unwrap();
    let (a, b) = rim.range();
    let n = 12;
    let points: Vec<Vec3> = (0..=n)
        .map(|i| rim.curve.point(a + (b - a) * i as f64 / n as f64))
        .collect();
    let bent = nurbix_nurbs::fit::interpolate_curve(&points, 3).unwrap();
    let curve = Curve::Nurbs(Arc::new(bent));
    let bent = Arc::new(nurbix_brep::Edge::new(curve, rim.start, rim.end, true));
    for c in p
        .faces
        .iter_mut()
        .flat_map(|f| &mut f.loops)
        .flat_map(|l| &mut l.coedges)
    {
        if Arc::ptr_eq(&c.edge, &rim) {
            c.edge = bent.clone();
        }
    }
    let (text, _) = there_and_back(&p, 3);
    let said = |w: &str| text.lines().filter(|l| l.starts_with(w)).count();
    assert_eq!((said("tedge-edge "), said("edge ")), (1, 1));
    assert_eq!((said("tcoedge-coedge "), said("coedge ")), (2, 2));
}

/// Whatever is done to a file, it is read or refused: no panic, and no waiting.
#[test]
fn a_spoilt_file_is_refused_or_read() {
    let coil = helix_sweep_local(&at(Profile::rectangle(1.0, 1.5), 4.0), 3.0, 1.0).unwrap();
    let (text, _) = write_sat(&[cone_part(3.0, 4.0), coil], "two");
    let words: Vec<&str> = text.split(' ').collect();
    let mut seed = 7u64;
    let mut dice = |n: usize| {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (seed >> 33) as usize % n
    };
    let odd = [
        "$-1",
        "$0",
        "$3",
        "$99999",
        "-1",
        "0",
        "1e308",
        "nan",
        "inf",
        "{",
        "}",
        "#",
        "@900000000",
        "@3",
        "forward",
        "reversed",
        "I",
        "F",
        "4294967296",
        "-0.5",
        "ref",
        "",
    ];
    for k in 0..400 {
        let mut w: Vec<&str> = words.clone();
        for _ in 0..=k % 3 {
            let at = dice(w.len());
            match dice(4) {
                0 => drop(w.remove(at)),
                1 => w[at] = words[dice(words.len())],
                _ => w[at] = odd[dice(odd.len())],
            }
        }
        let mut s = w.join(" ");
        if k % 7 == 0 {
            let mut at = dice(s.len());
            while !s.is_char_boundary(at) {
                at -= 1;
            }
            s.truncate(at);
        }
        let _ = read_sat(s.as_bytes());
    }
    for s in [
        "",
        " ",
        "700",
        "700 0 1 0",
        "ACIS BinaryFile",
        "\u{0}\u{1}\u{2}",
    ] {
        assert!(read_sat(s.as_bytes()).is_err(), "{s:?}");
    }
}

#[test]
fn other_versions_are_refused_by_name() {
    let e = read_sat(b"21500 0 1 0\n@1 a @1 b @1 c\n1 1e-6 1e-10\n").unwrap_err();
    assert!(e.contains("215.0") && e.contains("7.0"), "{e}");
}

/// What the files in the folder `SATS` give.
#[test]
#[ignore = "needs files"]
fn files() {
    fn walk(d: &std::path::Path, out: &mut Vec<std::path::PathBuf>) {
        for e in std::fs::read_dir(d).unwrap().flatten() {
            let p = e.path();
            match p.is_dir() {
                true => walk(&p, out),
                false if p.extension().is_some_and(|x| x == "sat") => out.push(p),
                _ => {}
            }
        }
    }
    let mut all = Vec::new();
    walk(
        std::path::Path::new(&std::env::var("SATS").unwrap()),
        &mut all,
    );
    all.sort();
    for p in all {
        let data = std::fs::read(&p).unwrap();
        let name = p.file_name().unwrap().to_string_lossy().into_owned();
        let faults = crate::build::check::faults(&data);
        if !faults.is_empty() {
            let n = faults.len();
            println!("FAULTS {name}: {n}: {}", faults[..n.min(4)].join("; "));
        }
        match read_sat(&data) {
            Err(e) => println!("SAT {name}: REFUSED {e}"),
            Ok(m) => {
                let mut said = Vec::new();
                for part in &m.parts {
                    if part.is_wire() {
                        said.push(format!("{} curves", part.wires.len()));
                        continue;
                    }
                    let mut t = TessParams::for_part(part);
                    t.deflection *= 0.1;
                    t.max_angle *= 0.3;
                    let (mut mesh, report) = tessellate_part(part, &t);
                    let volume = mesh.signed_volume();
                    mesh.weld(1e-6);
                    let bad = report.failed_faces;
                    said.push(format!(
                        "{} f {:.4}{}{} {bad} failed",
                        part.faces.len(),
                        volume,
                        if part.is_sheet() { " sheet" } else { "" },
                        if mesh.is_watertight() { "" } else { " open" },
                    ));
                }
                println!("SAT {name}: {} | {}", m.notes.join("; "), said.join(", "));
            }
        }
    }
}

#[test]
fn a_length_is_told_to_one_digit() {
    let say = crate::build::rounded;
    assert_eq!(
        [say(0.3), say(0.000312), say(2.5), say(0.0)],
        ["0.3", "0.0004", "3", "0"]
    );
}
