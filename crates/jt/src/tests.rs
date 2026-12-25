use crate::codec::{lag1, packet as decode_packet};
use crate::file::Cur;
use crate::topo::{decode, Symbols};
use crate::{read_jt, JtModel};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

/// Packs `(value, width)` fields most significant bit first into 32-bit words.
fn pack(fields: &[(u32, u32)]) -> (Vec<u32>, usize) {
    let mut bits = Vec::new();
    for &(v, w) in fields {
        for s in (0..w).rev() {
            bits.push((v >> s) & 1);
        }
    }
    let words = bits
        .chunks(32)
        .map(|c| {
            c.iter()
                .enumerate()
                .fold(0u32, |w, (i, &b)| w | (b << (31 - i)))
        })
        .collect();
    (words, bits.len())
}

/// A little-endian packet of `n` values with codec `codec` and the given code text.
fn packet(n: i32, codec: u8, words: &[u32], bits: usize) -> Vec<u8> {
    let mut p = n.to_le_bytes().to_vec();
    p.push(codec);
    p.extend_from_slice(&(bits as i32).to_le_bytes());
    for w in words {
        p.extend_from_slice(&w.to_le_bytes());
    }
    p
}

fn read(p: &[u8]) -> Result<Vec<i32>, String> {
    let mut c = Cur::new(p, 0, false);
    let v = decode_packet(&mut c, 0, false)?;
    assert_eq!(c.o, p.len(), "the packet is read to its end");
    Ok(v)
}

#[test]
fn null_and_empty_packets() {
    assert_eq!(read(&0i32.to_le_bytes()).unwrap(), Vec::<i32>::new());
    let p = packet(3, 0, &[7, u32::MAX, 0], 96);
    assert_eq!(read(&p).unwrap(), [7, -1, 0]);
}

#[test]
fn bitlength_fixed_fields_above_the_minimum() {
    // fixed: 0, min and max in 6-bit widths, then fields as wide as the range needs
    // min 3 and max 9 in 5 signed bits: fields of 3 bits
    let (w, n) = pack(&[
        (0, 1),
        (5, 6),
        (5, 6),
        (3, 5),
        (9, 5),
        (0, 3),
        (6, 3),
        (2, 3),
    ]);
    assert_eq!(read(&packet(3, 1, &w, n)).unwrap(), [3, 9, 5]);
    // an empty range repeats the minimum
    let (w, n) = pack(&[(0, 1), (4, 6), (4, 6), (5, 4), (5, 4)]);
    assert_eq!(read(&packet(4, 1, &w, n)).unwrap(), [5, 5, 5, 5]);
}

#[test]
fn bitlength_runs_around_a_mean() {
    // variable: 1, mean 100 (32 bits), 3-bit width changes, 3-bit run lengths;
    // width +2, run of 2 fields (+1, -2); width +0, run of 1 field (+1)
    let (w, n) = pack(&[
        (1, 1),
        (100, 32),
        (3, 3),
        (3, 3),
        (2, 3),
        (2, 3),
        (1, 2),
        (0b10, 2),
        (0, 3),
        (1, 3),
        (1, 2),
    ]);
    assert_eq!(read(&packet(3, 1, &w, n)).unwrap(), [101, 98, 101]);
    // a width change of +3 (the largest step) continues into the next change
    let (w, n) = pack(&[
        (1, 1),
        (0, 32),
        (3, 3),
        (3, 3),
        (3, 3),
        (1, 3),
        (1, 3),
        (0b1111, 4),
    ]);
    assert_eq!(read(&packet(1, 1, &w, n)).unwrap(), [-1]);
}

#[test]
fn chopper_joins_its_fields_and_adds_the_bias() {
    let mut p = 2i32.to_le_bytes().to_vec();
    p.extend_from_slice(&[4, 3]); // chopper, 3 high bits
    p.extend_from_slice(&100i32.to_le_bytes());
    p.push(5); // 5 bits in all: the low field has 2
    p.extend(packet(2, 0, &[3, 1], 64));
    p.extend(packet(2, 0, &[2, 3], 64));
    assert_eq!(read(&p).unwrap(), [100 + 14, 100 + 7]);
    // chop 0: the packet that follows is the data
    let mut q = 2i32.to_le_bytes().to_vec();
    q.extend_from_slice(&[4, 0]);
    q.extend(packet(2, 0, &[5, 6], 64));
    assert_eq!(read(&q).unwrap(), [5, 6]);
}

#[test]
fn arithmetic_with_every_value_out_of_band() {
    let mut p = 2i32.to_le_bytes().to_vec();
    p.push(3);
    p.extend_from_slice(&0i32.to_le_bytes()); // no code text
                                              // a probability table of one symbol: 16 + 6·3 + 32 header bits, then the entry
    let (t, _) = pack(&[
        (1, 16),
        (2, 6),
        (2, 6),
        (2, 6),
        (0, 32),
        (0, 2),
        (1, 2),
        (0, 2),
    ]);
    for w in &t[..3] {
        p.extend_from_slice(&w.to_be_bytes());
    }
    p.truncate(p.len() - 3); // 72 bits: 9 bytes
    p.extend(packet(2, 0, &[11, 12], 64));
    assert_eq!(read(&p).unwrap(), [11, 12]);
}

#[test]
fn corrupt_packets_are_refused() {
    // a huge count, a negative code text length, an unknown codec, a short code text
    assert!(read(&i32::MAX.to_le_bytes()).is_err());
    let mut neg = 2i32.to_le_bytes().to_vec();
    neg.push(0);
    neg.extend_from_slice(&(-1i32).to_le_bytes());
    assert!(read(&neg).is_err());
    assert!(read(&packet(2, 9, &[1, 2], 64)).is_err());
    let mut p = packet(2, 0, &[1, 2], 64);
    p.truncate(p.len() - 4);
    assert!(read(&p).is_err());
    // runs of zero length forever
    let (w, n) = pack(&[(1, 1), (0, 32), (3, 3), (3, 3)]);
    assert!(read(&packet(5, 1, &w, n)).is_err());
}

/// A JT 10 packet of `n` values.
fn read10(p: &[u8]) -> Result<Vec<i32>, String> {
    let mut c = Cur::new(p, 0, false);
    decode_packet(&mut c, 0, true)
}

#[test]
fn move_to_front_takes_new_values_and_window_places() {
    // offsets: new 7, new 9, window[1] = 7, window[0] = 7, new 4, window[2] = 9
    let mut p = 6i32.to_le_bytes().to_vec();
    p.push(5);
    p.extend(packet(3, 0, &[7, 9, 4], 96));
    p.extend(packet(6, 0, &[u32::MAX, u32::MAX, 1, 0, u32::MAX, 2], 192));
    assert_eq!(read10(&p).unwrap(), [7, 9, 7, 7, 4, 9]);
    // an offset past the window, and values that run out
    let mut far = 2i32.to_le_bytes().to_vec();
    far.push(5);
    far.extend(packet(1, 0, &[7], 32));
    far.extend(packet(2, 0, &[u32::MAX, 3], 64));
    assert!(read10(&far).is_err());
    let mut short = 2i32.to_le_bytes().to_vec();
    short.push(5);
    short.extend(packet(1, 0, &[7], 32));
    short.extend(packet(2, 0, &[u32::MAX, u32::MAX], 64));
    assert!(read10(&short).is_err());
}

#[test]
fn jt10_bitlength_and_tables() {
    // fixed width: 0, min 1 and max 7 as nibbles (4 signed bits + a stop bit each), 3-bit fields
    let (w, n) = pack(&[
        (0, 1),
        (1, 4),
        (0, 1),
        (7, 4),
        (0, 1),
        (0, 3),
        (6, 3),
        (2, 3),
    ]);
    assert_eq!(read10(&packet(3, 1, &w, n)).unwrap(), [1, 7, 3]);
    // runs: mean -2 (nibble 0xe, sign-extended), width +2, a run of 2: +1, -2
    let (w, n) = pack(&[(1, 1), (0xe, 4), (0, 1), (2, 4), (2, 4), (1, 2), (0b10, 2)]);
    assert_eq!(read10(&packet(2, 1, &w, n)).unwrap(), [-1, -4]);
    // an arithmetic packet whose table has no escape carries no out-of-band packet: with no
    // code text it ends after the table
    let mut p = 1i32.to_le_bytes().to_vec();
    p.push(3);
    p.extend_from_slice(&0i32.to_le_bytes());
    let (t, bits) = pack(&[(1, 16), (1, 6), (1, 7), (0, 32), (0, 1), (1, 1), (0, 1)]);
    let bytes: Vec<u8> = t.iter().flat_map(|w| w.to_be_bytes()).collect();
    p.extend_from_slice(&bytes[..bits.div_ceil(8)]);
    let mut c = Cur::new(&p, 0, false);
    assert!(
        decode_packet(&mut c, 0, true).is_err(),
        "no values without code text or escape"
    );
}

#[test]
fn lag1_primes_four_values() {
    assert_eq!(lag1(vec![1, 2, 3, 4, 1, 1, -2]), [1, 2, 3, 4, 5, 6, 4]);
}

/// The topology of the example block's finest level (a 100 × 80 × 60 box): 12 triangles,
/// 8 vertices, 24 normals; and the hash its file stores with it.
fn block() -> Symbols {
    Symbols {
        degrees: [
            vec![5, 6, 4, 5, 4, 5, 3],
            vec![4],
            vec![],
            vec![],
            vec![],
            vec![],
            vec![],
            vec![],
        ],
        valences: vec![3; 12],
        groups: vec![0, 4, 1, 1, 4, 3, 5, 3, 2, 5, 2, 0],
        flags: vec![0; 12],
        masks: [
            vec![],
            vec![7],
            vec![7, 13, 7],
            vec![22, 26, 21],
            vec![21],
            vec![],
            vec![],
            vec![],
        ],
        mask7_mid: vec![],
        mask7_top: vec![],
        v10: false,
        large: vec![],
        split_faces: vec![],
        split_positions: vec![],
    }
}

#[test]
fn the_block_topology_matches_its_hash_and_closes() {
    let s = block();
    assert_eq!(s.hash(), 0xd4dc_1562);
    let d = decode(&s).unwrap();
    assert_eq!((d.vertices(), d.faces(), d.attributes), (12, 8, 24));
    // closed and consistently oriented: every directed edge once, and its reverse once
    let mut edges = HashMap::new();
    for v in 0..d.vertices() {
        let r = d.ring(v);
        assert!(r.iter().all(|&f| f >= 0));
        for i in 0..r.len() {
            *edges.entry((r[i], r[(i + 1) % r.len()])).or_insert(0) += 1;
        }
    }
    assert_eq!(edges.len(), 36);
    assert!(edges
        .iter()
        .all(|(&(a, b), &n)| n == 1 && edges.get(&(b, a)) == Some(&1)));
    // a symbol too many is refused, as is a missing one
    let mut more = block();
    more.valences.push(3);
    assert!(decode(&more).is_err());
    let mut fewer = block();
    fewer.degrees[0].pop();
    assert!(decode(&fewer).is_err());
}

const CTC01: &[u8] = include_bytes!("../tests/data/nist-ctc-01-part.jt");
const FTC11: &[u8] = include_bytes!("../tests/data/nist-ftc-11-part.jt");

fn size(m: &JtModel) -> [f64; 3] {
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    for p in &m.bodies() {
        let (a, b) = p.mesh.bounds().unwrap();
        for (k, (x, y)) in [(a.x, b.x), (a.y, b.y), (a.z, b.z)].into_iter().enumerate() {
            lo[k] = lo[k].min(x);
            hi[k] = hi[k].max(y);
        }
    }
    [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]]
}

fn closed(m: &JtModel) -> bool {
    m.bodies().iter().all(|p| {
        let mut w = p.mesh.clone();
        w.weld(1e-9);
        w.is_watertight()
    })
}

#[test]
fn nist_ctc_01_reads_at_its_size_and_volume() {
    let m = read_jt(CTC01).unwrap();
    assert_eq!(m.bodies().len(), 1);
    let s = size(&m);
    for (got, want) in s.iter().zip([800.0, 450.0, 150.0]) {
        assert!((got - want).abs() < 1e-3, "size {s:?}");
    }
    // the STEP solid of the same part has 14 642 125.7 mm³; the triangles, 0.1 % more
    let v = m.parts[0].mesh.signed_volume();
    assert!((v / 14_642_125.7 - 1.0).abs() < 2e-3, "volume {v}");
    assert!(closed(&m));
    assert!(m.notes.iter().any(|n| n.contains("metres assumed")));
    assert!(m.notes[0].starts_with("JT 9.4"));
}

#[test]
fn nist_ftc_11_reads_at_its_size_and_volume() {
    let m = read_jt(FTC11).unwrap();
    let s = size(&m);
    // a round outline: its polygon falls short of the 63 mm diameter by the chord height
    for (got, want) in s.iter().zip([63.0, 63.0, 3.0]) {
        assert!(got <= &(want + 1e-3) && want - got < 0.15, "size {s:?}");
    }
    // the STEP solid: 5116.55 mm³
    let v = m
        .bodies()
        .iter()
        .map(|p| p.mesh.signed_volume())
        .sum::<f64>();
    assert!((v / 5116.55 - 1.0).abs() < 1e-2, "volume {v}");
    assert!(closed(&m));
    // normals point out of the triangles they belong to
    let mesh = &m.parts[0].mesh;
    let mut agree = 0;
    for t in 0..mesh.triangles.len() {
        if let Some(n) = mesh.face_normal(t) {
            agree += mesh.triangles[t]
                .iter()
                .filter(|&&i| mesh.normals[i as usize].dot(n) > 0.0)
                .count();
        }
    }
    assert!(agree as f64 > 0.97 * 3.0 * mesh.triangles.len() as f64);
}

const MTC: &[u8] = include_bytes!("../tests/data/nist-mtc-assembly.jt");

#[test]
fn nist_mtc_assembly_places_its_parts() {
    // JT 10.5: xz segments, move-to-front packets, an inch assembly with 36 placed parts
    let m = read_jt(MTC).unwrap();
    assert_eq!(m.bodies().len(), 36);
    let s = size(&m);
    for (got, want) in s.iter().zip([152.4, 101.6, 107.65]) {
        assert!((got - want).abs() < 0.01, "size {s:?}");
    }
    assert!(closed(&m));
    let count = |what: &str| m.bodies().iter().filter(|p| p.name.contains(what)).count();
    assert_eq!(count("HEX NUT"), 10);
    assert_eq!(count("SOCKET HEAD CAP SCREW"), 18);
    // the ten nuts are copies of one part: equal volumes, different places
    let bodies = m.bodies();
    let nuts: Vec<_> = bodies
        .iter()
        .filter(|p| p.name.contains("HEX NUT"))
        .collect();
    let v0 = nuts[0].mesh.signed_volume();
    assert!(v0 > 0.0);
    assert!(nuts
        .iter()
        .all(|n| (n.mesh.signed_volume() / v0 - 1.0).abs() < 1e-6));
    let centres: Vec<_> = nuts.iter().map(|n| n.mesh.centroid().unwrap()).collect();
    for i in 0..centres.len() {
        for j in 0..i {
            assert!((centres[i] - centres[j]).length() > 1.0);
        }
    }
    assert!(m.notes.iter().all(|n| !n.contains("metres assumed")));
    // its eight parts are read once each, in the assemblies the file has them in: ten nuts,
    // each an assembly with the one nut in it
    assert_eq!((m.parts.len(), m.placed.len()), (8, 36));
    let tree = m.tree.as_ref().unwrap();
    let top = &tree.products[tree.roots[0]];
    assert_eq!(top.name, "NIST mtc crada assembly");
    let name = |k: usize| tree.products[k].name.as_str();
    let nuts = top.kids.iter().filter(|u| name(u.product).contains("NUT"));
    let nuts: Vec<usize> = nuts.map(|u| u.product).collect();
    assert_eq!(nuts.len(), 10);
    assert!(nuts.iter().all(|k| *k == nuts[0]));
    let nut = &tree.products[nuts[0]];
    assert!(nut.parts.is_empty() && nut.kids.len() == 1);
    assert_eq!(tree.products[nut.kids[0].product].parts.len(), 1);
}

/// The distance from `p` to triangle `t`.
fn to_triangle(p: Vec3, [a, b, c]: [Vec3; 3]) -> f64 {
    let n = (b - a).cross(c - a);
    let inside = [(a, b), (b, c), (c, a)]
        .iter()
        .all(|&(u, v)| (v - u).cross(p - u).dot(n) >= 0.0);
    if inside && n.length() > 0.0 {
        return ((p - a).dot(n) / n.length()).abs();
    }
    [(a, b), (b, c), (c, a)]
        .iter()
        .map(|&(u, v)| {
            let d = v - u;
            let t = ((p - u).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
            (p - (u + d * t)).length()
        })
        .fold(f64::MAX, f64::min)
}

#[test]
fn nist_mtc_breps_lie_on_their_triangles() {
    // each part's exact body (Parasolid XT in the file), placed through the same transforms
    // and units as its triangles, runs over the triangles' surface
    let m = read_jt(MTC).unwrap();
    let params = nurbix_brep::TessParams {
        deflection: 0.05,
        max_angle: 0.3,
        refine: false,
    };
    let bodies = m.bodies();
    let breps: Vec<_> = bodies.iter().filter(|p| p.brep.is_some()).collect();
    // 35 parts close when tessellated (21 before the slanted extrusions' inverse and the
    // seeds per knot span); one empty segment stays triangles
    assert_eq!(breps.len(), 35);
    let mut worst = Vec::new();
    for p in &breps {
        let (t, _) = nurbix_brep::tessellate_part(p.brep.as_ref().unwrap(), &params);
        let tris: Vec<[Vec3; 3]> = (0..p.mesh.triangles.len())
            .map(|i| p.mesh.triangle_vertices(i))
            .collect();
        let step = (t.vertices.len() / 60).max(1);
        let mut far: f64 = 0.0;
        for q in t.vertices.iter().step_by(step) {
            let d = tris
                .iter()
                .map(|&tr| to_triangle(*q, tr))
                .fold(f64::MAX, f64::min);
            far = far.max(d);
        }
        worst.push((far, p.name.clone()));
    }
    worst.sort_by(|a, b| b.0.total_cmp(&a.0));
    eprintln!("{:?}", &worst[..5]);
    // the triangles are a coarse tessellation of the same surfaces: chord heights apart
    assert!(worst.iter().all(|(d, _)| *d < 0.5), "{:?}", &worst[..3]);
}

#[test]
fn truncated_and_corrupt_files_do_not_panic() {
    for cut in (0..CTC01.len()).step_by(211) {
        assert!(read_jt(&CTC01[..cut]).is_err());
    }
    let mut data = CTC01.to_vec();
    for at in (100..data.len()).step_by(97) {
        let keep = data[at];
        data[at] ^= 0x5a;
        let _ = read_jt(&data);
        data[at] = keep;
    }
}

#[test]
fn a_truncated_or_corrupt_jt10_file_does_not_panic() {
    let f = crate::file::JtFile::open(MTC).unwrap();
    let lsg = f.entries.iter().find(|e| e.kind == 1).unwrap();
    let (start, end) = (lsg.offset, lsg.offset + lsg.length);
    for cut in [0, 50, 100, start, start + 30, (start + end) / 2] {
        assert!(read_jt(&MTC[..cut]).is_err());
    }
    let mut data = MTC.to_vec();
    for at in (0..end).step_by(end / 12) {
        data[at] ^= 0x5a;
        let _ = read_jt(&data);
        data[at] ^= 0x5a;
    }
}

#[test]
fn other_versions_are_refused_with_a_message() {
    let mut v11 = CTC01.to_vec();
    v11[8..11].copy_from_slice(b"11.");
    let e = read_jt(&v11).err().unwrap();
    assert!(e.contains("JT 11."), "{e}");
    let mut v8 = CTC01.to_vec();
    v8[8] = b'8';
    let e = read_jt(&v8).err().unwrap();
    assert!(e.contains("JT 8.4") && e.contains("JT 9"), "{e}");
    assert!(read_jt(b"not a jt file at all").is_err());
}

/// Every `.jt` file of `NURBIX_JT_SAMPLES` (a directory): JT 9 files read, the others are
/// refused; known samples are checked further.
#[test]
fn sample_files() {
    let Ok(dir) = std::env::var("NURBIX_JT_SAMPLES") else {
        return;
    };
    let mut paths: Vec<_> = std::fs::read_dir(&dir)
        .unwrap()
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().is_some_and(|e| e == "jt"))
        .collect();
    paths.sort();
    for p in paths {
        let data = std::fs::read(&p).unwrap();
        let name = p.file_name().unwrap().to_string_lossy().to_string();
        let r = read_jt(&data);
        if !(data[8..10] == *b"9." || data[8..11] == *b"10.") {
            assert!(r.is_err(), "{name}");
            eprintln!("{name}: refused ({})", r.err().unwrap());
            continue;
        }
        let m = r.unwrap_or_else(|e| panic!("{name}: {e}"));
        let tris: usize = m.bodies().iter().map(|p| p.mesh.triangles.len()).sum();
        eprintln!(
            "{name}: {} parts, {tris} triangles, size {:?}, {:?}",
            m.bodies().len(),
            size(&m).map(|x| (x * 1000.0).round() / 1000.0),
            m.notes
        );
        assert!(!m.parts.is_empty(), "{name}");
        if name.starts_with("example_block") {
            assert_eq!((m.bodies().len(), tris), (1, 12));
            let s = size(&m);
            assert!(s
                .iter()
                .zip([100.0, 80.0, 60.0])
                .all(|(a, b)| (a - b).abs() < 1e-4));
            let c = m.parts[0].color.unwrap();
            assert!((c[0] - 0.596_063).abs() < 1e-5 && (c[2] - 0.686_259).abs() < 1e-5);
            let want = if name.contains("10.3") {
                "_model1_117"
            } else {
                "example_block_750"
            };
            assert_eq!(m.parts[0].name, want);
        }
        if name.starts_with("SampleJT_Server") {
            // mm parts in an inch assembly: the transforms scale them
            let bodies = m.bodies();
            let board = bodies
                .iter()
                .find(|p| p.name == "mother_board_SOLIDS")
                .unwrap();
            let (a, b) = board.mesh.bounds().unwrap();
            let mut d = [b.x - a.x, b.y - a.y, b.z - a.z];
            d.sort_by(f64::total_cmp);
            assert!(
                (d[2] - 240.0).abs() < 0.01 && (d[1] - 136.0).abs() < 0.01,
                "{d:?}"
            );
            let cover = bodies
                .iter()
                .find(|p| p.name == "front_cover_SOLIDS")
                .unwrap();
            let (a, b) = cover.mesh.bounds().unwrap();
            let mut d = [b.x - a.x, b.y - a.y, b.z - a.z];
            d.sort_by(f64::total_cmp);
            assert!((d[1] - 24.8 * 25.4).abs() < 0.01 && (d[2] - 54.8 * 25.4).abs() < 0.01);
            // the parts inside the covers' envelope, but the wheels, feet, handles and the
            // laptop on top
            let env: Vec<_> = bodies
                .iter()
                .filter(|p| p.name.starts_with("front_cover") || p.name.starts_with("rear_cover"))
                .chain(bodies.iter().filter(|p| p.name.starts_with("chassis_rack")))
                .map(|p| p.mesh.bounds().unwrap())
                .collect();
            let lo = env.iter().fold([f64::MAX; 3], |l, (a, _)| {
                [l[0].min(a.x), l[1].min(a.y), l[2].min(a.z)]
            });
            let hi = env.iter().fold([f64::MIN; 3], |h, (_, b)| {
                [h[0].max(b.x), h[1].max(b.y), h[2].max(b.z)]
            });
            let outside = bodies
                .iter()
                .filter(|p| {
                    let (a, b) = p.mesh.bounds().unwrap();
                    [
                        a.x - lo[0],
                        a.y - lo[1],
                        a.z - lo[2],
                        hi[0] - b.x,
                        hi[1] - b.y,
                        hi[2] - b.z,
                    ]
                    .iter()
                    .any(|&g| g < -25.4)
                })
                .count();
            assert!(outside < bodies.len() / 20, "{outside} of {}", bodies.len());
        }
    }
}
