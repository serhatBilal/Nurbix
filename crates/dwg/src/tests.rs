use crate::container::{decompress18, decompress21};
use crate::{read_dwg, DwgDrawing, Entity};
use std::collections::BTreeMap;

const R2000: &[u8] = include_bytes!("../tests/data/acadsharp_sample_AC1015.dwg");
const R2007: &[u8] = include_bytes!("../tests/data/acadsharp_sample_AC1021.dwg");
const R2018: &[u8] = include_bytes!("../tests/data/acadsharp_export_sample.dwg");

fn kinds(d: &DwgDrawing) -> BTreeMap<&'static str, usize> {
    let mut m = BTreeMap::new();
    for e in &d.entities {
        *m.entry(match e {
            Entity::Line { .. } => "line",
            Entity::Circle { .. } => "circle",
            Entity::Arc { .. } => "arc",
            Entity::Poly { .. } => "poly",
            Entity::Ellipse { .. } => "ellipse",
            Entity::Spline(_) => "spline",
            Entity::Insert(_) => "insert",
        })
        .or_default() += 1;
    }
    m
}

/// What ACadSharp's DXF of the same drawing (sample_AC1018_ascii.dxf) holds in its ENTITIES
/// section, to its six decimals.
fn is_the_sample_drawing(d: &DwgDrawing, units: Option<i32>) {
    assert_eq!(
        kinds(d),
        BTreeMap::from([
            ("arc", 1),
            ("circle", 8),
            ("ellipse", 1),
            ("insert", 6),
            ("line", 26),
            ("poly", 22),
            ("spline", 2)
        ])
    );
    assert_eq!(d.insunits, units);
    // the blocks they place, with their base points (all at the origin here) and contents:
    // MyBlock two lines and a circle (its attribute definition is not read), my_block_v2 a
    // polyline, the others a circle each
    let mut placed: Vec<(usize, &str)> = d
        .entities
        .iter()
        .filter_map(|e| match e {
            Entity::Insert(i) => d.blocks.get(&i.block),
            _ => None,
        })
        .map(|b| {
            assert_eq!(b.base, [0.0; 3]);
            let first = match b.entities.first() {
                Some(Entity::Line { .. }) => "line",
                Some(Entity::Circle { .. }) => "circle",
                Some(Entity::Poly { .. }) => "poly",
                _ => "other",
            };
            (b.entities.len(), first)
        })
        .collect();
    placed.sort();
    assert_eq!(
        placed,
        [
            (1, "circle"),
            (1, "circle"),
            (1, "circle"),
            (1, "poly"),
            (1, "poly"),
            (3, "line")
        ]
    );
    let mut lines = 0.0;
    let mut radii = 0.0;
    let (mut closed, mut verts, mut bulges) = (0, 0, 0.0);
    for e in &d.entities {
        match e {
            Entity::Line { a, b, .. } => lines += a[0] + a[1] + b[0] + b[1],
            Entity::Circle { r, .. } => radii += r,
            Entity::Arc { c, r, a0, a1, .. } => {
                for (got, want) in [c[0], c[1], *r, *a0, *a1]
                    .iter()
                    .zip([56.351792, 4.697602, 3.044494, 5.952333, 2.810740])
                {
                    assert!((got - want).abs() < 1e-6, "{got} vs {want}");
                }
            }
            Entity::Poly {
                verts: v,
                closed: c,
                ..
            } => {
                closed += usize::from(*c);
                verts += v.len();
                bulges += v.iter().map(|x| x.1).sum::<f64>();
            }
            Entity::Ellipse {
                c,
                major,
                ratio,
                a0,
                a1,
                ext,
            } => {
                for (got, want) in [c[0], c[1], major[0], major[1], *ratio, *a0, *a1, ext[2]]
                    .iter()
                    .zip([
                        68.000517,
                        4.185210,
                        -5.101255,
                        0.0,
                        0.640373,
                        0.0,
                        std::f64::consts::TAU,
                        1.0,
                    ])
                {
                    assert!((got - want).abs() < 1e-6, "{got} vs {want}");
                }
            }
            Entity::Insert(_) => {}
            Entity::Spline(s) => {
                // two cubic Bézier spans, the second 16.268877 above the first
                assert_eq!((s.degree, s.closed), (3, false));
                assert_eq!(s.knots, [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]);
                // R2013 and later keep the second by its two fit points: its control points are
                // made from them
                assert!(s.weights.is_empty() && (s.fit.is_empty() || s.fit.len() == 2));
                let xs: Vec<f64> = s.ctrl.iter().map(|p| p[0]).collect();
                for (got, want) in xs
                    .iter()
                    .zip([250.458791, 254.713771, 259.387964, 259.224551])
                {
                    assert!((got - want).abs() < 1e-6, "{got} vs {want}");
                }
                let y = s.ctrl[0][1];
                assert!(
                    (y - 1.157147).abs() < 1e-6 || (y - 17.426024).abs() < 1e-6,
                    "{y}"
                );
                // the same shape, 16.268877 apart
                let ys: Vec<f64> = s.ctrl.iter().map(|p| p[1] - y).collect();
                for (got, want) in ys.iter().zip([0.0, 10.828957, 0.077097, 9.861480]) {
                    assert!((got - want).abs() < 1e-6, "{got} vs {want}");
                }
            }
        }
    }
    assert!((lines - 5167.0743).abs() < 1e-3, "{lines}");
    assert!((radii - 54.72559).abs() < 1e-5, "{radii}");
    // 21 light-weight polylines (18 closed, 93 vertices) and a 3D polyline of 5
    assert_eq!((closed, verts), (18, 98));
    assert!((bulges - 0.28057).abs() < 1e-5, "{bulges}");
    let three_d = d
        .entities
        .iter()
        .find_map(|e| match e {
            Entity::Poly { verts, .. }
                if verts
                    .first()
                    .is_some_and(|v| (v.0[0] - 232.601721).abs() < 1e-6) =>
            {
                Some(verts)
            }
            _ => None,
        })
        .expect("the 3D polyline");
    assert_eq!(three_d.len(), 5);
    assert!(
        (three_d[4].0[0] - 225.744949).abs() < 1e-6 && (three_d[4].0[1] - 9.922907).abs() < 1e-6
    );
}

#[test]
fn an_r2000_file_reads_as_its_dxf() {
    let d = read_dwg(R2000).unwrap();
    assert_eq!(d.version, "R2000");
    is_the_sample_drawing(&d, Some(1));
    // the kinds not read, by DXF name
    for k in ["TEXT", "MTEXT", "DIMENSION", "HATCH", "VIEWPORT"] {
        assert!(d.skipped.contains_key(k), "{k}: {:?}", d.skipped);
    }
    assert_eq!(d.skipped.get("TEXT"), Some(&29));
    assert_eq!(d.skipped.get("DIMENSION"), Some(&11));
    assert!(!d.skipped.contains_key("SPLINE") && !d.skipped.contains_key("ELLIPSE"));
    assert!(!d.skipped.contains_key("INSERT"));
}

#[test]
fn an_r2007_file_reads_as_its_dxf() {
    let d = read_dwg(R2007).unwrap();
    assert_eq!(d.version, "R2007");
    is_the_sample_drawing(&d, Some(1));
    // class-made kinds are named from the classes' string stream
    assert_eq!(d.skipped.get("MULTILEADER"), Some(&15));
    assert_eq!(d.skipped.get("TEXT"), Some(&29));
}

#[test]
fn an_r2018_file_reads() {
    let d = read_dwg(R2018).unwrap();
    assert_eq!(d.version, "R2018");
    assert_eq!(
        kinds(&d),
        BTreeMap::from([
            ("arc", 3),
            ("circle", 35),
            ("ellipse", 1),
            ("insert", 1),
            ("line", 14),
            ("poly", 3)
        ])
    );
    assert_eq!(d.insunits, Some(4));
}

#[test]
fn damaged_files_are_refused_without_panicking() {
    for data in [R2000, R2007, R2018] {
        let n = data.len();
        for cut in (0..n).step_by(n / 61) {
            let _ = read_dwg(&data[..cut]);
        }
        let mut bad = data.to_vec();
        for k in (0..n).step_by(n / 37) {
            bad[k] ^= 0x5a;
            let _ = read_dwg(&bad);
            bad[k] ^= 0x5a;
        }
    }
    assert!(read_dwg(b"AC1012....").unwrap_err().contains("R13"));
    assert!(read_dwg(b"AC1009....").unwrap_err().contains("not read"));
    assert!(read_dwg(b"not a dwg").unwrap_err().contains("not a DWG"));
}

#[test]
fn decompressors_follow_their_opcodes() {
    // R2004: a literal run of 4 (length code 1), then opcode 0x7c: 6 bytes copied from 4
    // back ((0 << 2 | 3) + 1), then the end
    let src = [0x01, b'a', b'b', b'c', b'd', 0x7c, 0x00, 0x11];
    assert_eq!(decompress18(&src, 10).unwrap(), b"abcdabcdab");
    assert!(decompress18(&[0x01, 1, 2, 3, 4, 0x7c, 0x40, 0x11], 10).is_err());
    // R2007: a literal of 22 bytes (length code 0x0e) comes back in the block order of the
    // specification's table: 2 [20], 4 [16], 16 [0], the 16 as 8 [8], 8 [0]
    let src: Vec<u8> = std::iter::once(0x0e).chain(1..=22).collect();
    let out = decompress21(&src, 22).unwrap();
    let want: Vec<u8> = [22, 21, 17, 18, 19, 20]
        .into_iter()
        .chain(9..=16)
        .chain(1..=8)
        .collect();
    assert_eq!(out, want);
}

/// Every DWG of `NURBIX_DWG_SAMPLES` (a directory) reads; ACadSharp's `sample_AC*.dwg` are the
/// one drawing.
#[test]
fn sample_files() {
    let Ok(dir) = std::env::var("NURBIX_DWG_SAMPLES") else {
        return;
    };
    let mut paths: Vec<_> = std::fs::read_dir(&dir)
        .unwrap()
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().is_some_and(|e| e.eq_ignore_ascii_case("dwg")))
        .collect();
    paths.sort();
    for p in paths {
        let name = p.file_name().unwrap().to_string_lossy().to_string();
        let d = read_dwg(&std::fs::read(&p).unwrap()).unwrap_or_else(|e| panic!("{name}: {e}"));
        eprintln!(
            "{name}: {} {:?} units {:?}, not read {:?}",
            d.version,
            kinds(&d),
            d.insunits,
            d.skipped
        );
        if name.starts_with("sample_AC") {
            // R14 has no INSUNITS
            let units = (name != "sample_AC1014.dwg").then_some(1);
            is_the_sample_drawing(&d, units);
            assert!(!d.skipped.contains_key("BLOCK"));
        }
    }
}

#[test]
fn fit_points_make_the_control_points_autocad_keeps() {
    use crate::{interpolate, Param};
    // two points and their end derivatives: the Bézier of the samples' second spline
    let (k, c) = interpolate(
        &[[250.458791, 17.426024, 0.0], [259.224551, 27.287505, 0.0]],
        Some([12.764941, 32.486872, 0.0]),
        Some([-0.490239, 29.353149, 0.0]),
        Param::Uniform,
    )
    .unwrap();
    assert_eq!(k, [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]);
    let want = [
        [250.458791, 17.426024],
        [254.713771, 28.254981],
        [259.387964, 17.503122],
        [259.224551, 27.287505],
    ];
    for (p, w) in c.iter().zip(want) {
        assert!(
            (p[0] - w[0]).abs() < 1e-6 && (p[1] - w[1]).abs() < 1e-6,
            "{p:?}"
        );
    }
    // a cubic through points of a cubic, with its end derivatives, is that cubic: y = x^3 on
    // x = 0, 1, 3, 4 (chord parameters are not x, so use uniform ones on a uniform cubic)
    let f = |t: f64| [4.0 * t, 64.0 * t * t * t, 0.0];
    let df = |t: f64| [4.0, 192.0 * t * t, 0.0];
    let pts: Vec<[f64; 3]> = (0..=4).map(|i| f(i as f64 / 4.0)).collect();
    let (k, c) = interpolate(&pts, Some(df(0.0)), Some(df(1.0)), Param::Uniform).unwrap();
    assert_eq!(k.len(), pts.len() + 6);
    // evaluated at the middle point's parameter by de Boor on the result (the basis of the
    // span holding 0.5)
    let span = 5;
    let nb = super::objects::basis_for_tests(&k, span, 0.5);
    let y: f64 = (0..4).map(|i| nb[i] * c[span - 3 + i][1]).sum();
    assert!((y - 8.0).abs() < 1e-9, "{y}");
    // too few or coinciding points
    assert!(interpolate(&[[0.0; 3]], None, None, Param::Chord).is_none());
    assert!(interpolate(&[[0.0; 3], [0.0; 3]], None, None, Param::Chord).is_none());
}

/// A page with every kind of thing on it, and `more` lines beside.
fn a_page(more: usize) -> crate::Page {
    use crate::{Item, Layer, Page};
    let layer = |name, color, width, dashes| Layer {
        name,
        color,
        width,
        dashes,
    };
    let text = |at, angle, centred, text: &str| Item::Text {
        at,
        height: 2.5,
        angle,
        centred,
        text: text.into(),
    };
    let mut items = vec![
        (
            0,
            Item::Line {
                a: [10.0, 20.0],
                b: [110.0, 20.0],
            },
        ),
        (
            1,
            Item::Path(vec![[0.0, 0.0], [5.0, 1.0], [9.0, 3.5], [9.0, 8.0]]),
        ),
        (
            0,
            Item::Circle {
                c: [50.0, 60.0],
                r: 12.5,
            },
        ),
        (
            1,
            Item::Arc {
                c: [80.0, 60.0],
                r: 7.0,
                a0: -0.5,
                a1: 1.25,
            },
        ),
        (0, Item::Fill([[1.0, 1.0], [2.0, 1.0], [1.5, 3.0]])),
        (0, text([30.0, 40.0], 0.0, None, "%%c12 H7")),
        (0, text([60.0, 40.0], 1.0, Some(14.0), "Şaft \u{1f600}")),
        // what is no drawing at all is left out
        (
            0,
            Item::Line {
                a: [f64::NAN, 0.0],
                b: [1.0, 0.0],
            },
        ),
        (
            7,
            Item::Circle {
                c: [0.0, 0.0],
                r: 1.0,
            },
        ),
    ];
    items.extend((0..more).map(|k| {
        let x = k as f64;
        (
            k % 2,
            Item::Line {
                a: [x, 0.0],
                b: [x, 1.0],
            },
        )
    }));
    Page {
        size: [420.0, 297.0],
        layers: vec![
            layer("VISIBLE", 7, 50, &[]),
            layer("HIDDEN", 8, 25, &[1.5, -1.0]),
        ],
        items,
        when: [2_461_041, 43_200_000],
    }
}

#[test]
fn a_drawing_written_reads_back() {
    let d = read_dwg(&crate::write_dwg(&a_page(0))).unwrap();
    assert_eq!((d.version.as_str(), d.insunits), ("R2000", Some(4)));
    assert_eq!(
        kinds(&d),
        BTreeMap::from([("arc", 1), ("circle", 1), ("line", 1), ("poly", 1)])
    );
    // the filled triangle and the texts are kinds the reader counts alone
    let of = |k: &str| d.skipped.get(k).copied().unwrap_or(0);
    assert_eq!(
        (of("SOLID"), of("TEXT"), d.skipped.len()),
        (1, 2, 2),
        "{:?}",
        d.skipped
    );
    let up = [0.0, 0.0, 1.0];
    assert!(d.entities.contains(&Entity::Line {
        a: [10.0, 20.0, 0.0],
        b: [110.0, 20.0, 0.0],
        ext: up
    }));
    assert!(d.entities.contains(&Entity::Circle {
        c: [50.0, 60.0, 0.0],
        r: 12.5,
        ext: up
    }));
    assert!(d
        .entities
        .iter()
        .any(|e| matches!(e, Entity::Arc { r, a0, a1, .. }
        if *r == 7.0 && (a0 - (std::f64::consts::TAU - 0.5)).abs() < 1e-12 && *a1 == 1.25)));
    let bent: Vec<_> = [[0.0, 0.0], [5.0, 1.0], [9.0, 3.5], [9.0, 8.0]]
        .map(|p| (p, 0.0))
        .into();
    assert!(d
        .entities
        .iter()
        .any(|e| matches!(e, Entity::Poly { verts, closed: false, .. }
        if *verts == bent)));
    // nothing on it, and more than one piece of the object map holds
    assert!(read_dwg(&crate::write_dwg(&crate::Page::default()))
        .unwrap()
        .entities
        .is_empty());
    let d = read_dwg(&crate::write_dwg(&a_page(5000))).unwrap();
    assert_eq!(kinds(&d)["line"], 5001);
}

/// Every checksum of the file, by the places its header tells, as `tests/data`'s file made by
/// AutoCAD has them.
#[test]
fn what_is_written_is_put_together_as_autocad_does() {
    use crate::write::crc;
    let le = |b: &[u8], o: usize| u32::from_le_bytes(b[o..o + 4].try_into().unwrap()) as usize;
    let short = |b: &[u8], o: usize| u16::from_le_bytes([b[o], b[o + 1]]);
    for (b, name) in [
        (R2000.to_vec(), "sample"),
        (crate::write_dwg(&a_page(3000)), "own"),
    ] {
        let n = le(&b, 0x15);
        let end = 0x19 + 9 * n;
        assert_eq!(short(&b, end), crc(&b[..end]), "{name}");
        let at = |k: usize| (le(&b, 0x1a + 9 * k), le(&b, 0x1e + 9 * k));
        // the variables and the classes, between marks that are each other turned over
        for k in [0, 1] {
            let (o, size) = at(k);
            let data = le(&b, o + 16);
            assert_eq!(size, data + 38, "{name} {k}");
            assert_eq!(short(&b, o + 20 + data), crc(&b[o + 16..o + 20 + data]));
            let (from, to) = (&b[o..o + 16], &b[o + size - 16..o + size]);
            assert!(from.iter().zip(to).all(|(x, y)| *x == !*y));
        }
        // the map of the objects, and each of them
        let (mut o, size) = at(2);
        let end = o + size;
        loop {
            let n = usize::from(u16::from_be_bytes([b[o], b[o + 1]]));
            assert_eq!(
                u16::from_be_bytes([b[o + n], b[o + n + 1]]),
                crc(&b[o..o + n])
            );
            assert!(n <= 2034);
            o += n + 2;
            if n == 2 {
                break;
            }
        }
        assert_eq!(o, end, "{name}");
        let map = crate::container::r15(&b).unwrap().map;
        for (h, o) in &map {
            let mut bits = crate::bits::Bits::at(&b, *o);
            let size = bits.ms().unwrap() as usize;
            let end = bits.p / 8 + size;
            assert_eq!(short(&b, end), crc(&b[*o..end]), "{name} {h:x}");
        }
        // the second header
        let mark = [0xD4, 0x7B, 0x21, 0xCE, 0x28, 0x93, 0x9F, 0xBF];
        let o = b.windows(8).rposition(|w| w == mark).unwrap();
        let size = le(&b, o + 16);
        assert_eq!(b[o + 16 + size], !mark[0]);
        assert_eq!(
            short(&b, o + size + 6),
            crc(&b[o + 16..o + size + 6]),
            "{name}"
        );
    }
}
