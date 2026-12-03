use super::*;
use nurbix_nurbs::Vec3;

/// A bit decoder written from the coding rules (not from `Writer`): the code register follows
/// the stream 16 bits at a time and is rescaled with `low` and `high`.
struct Reader<'a> {
    data: &'a [u8],
    at: usize,
    high: u32,
    low: u32,
    code: u32,
    primed: bool,
    contexts: Contexts,
}

impl<'a> Reader<'a> {
    fn new(data: &'a [u8]) -> Reader<'a> {
        Reader {
            data,
            at: 0,
            high: 0xFFFF,
            low: 0,
            code: 0,
            primed: false,
            contexts: Contexts::default(),
        }
    }

    fn next_bit(&mut self) -> u32 {
        let b = self
            .data
            .get(self.at / 8)
            .map_or(0, |byte| (byte >> (self.at % 8)) & 1);
        self.at += 1;
        u32::from(b)
    }

    fn symbol(&mut self, ctx: u32) -> u32 {
        if !self.primed {
            for _ in 0..16 {
                self.code = (self.code << 1) | self.next_bit();
            }
            self.primed = true;
        }
        let total = self.contexts.total(ctx);
        let range = self.high + 1 - self.low;
        let target = ((self.code - self.low + 1) * total - 1) / range;
        let sym = if Contexts::adaptive(ctx) {
            (0..=MAX_SYMBOL)
                .find(|&s| {
                    let below = self.contexts.below(ctx, s);
                    below <= target && target < below + self.contexts.frequency(ctx, s)
                })
                .expect("a symbol")
        } else {
            target + 1
        };
        let below = self.contexts.below(ctx, sym);
        let freq = self.contexts.frequency(ctx, sym);
        self.high = self.low + range * (below + freq) / total - 1;
        self.low += range * below / total;
        self.contexts.add(ctx, sym);
        while self.high & HALF == self.low & HALF {
            self.high = ((self.high & !HALF) << 1) | 1;
            self.low = (self.low & !HALF) << 1;
            self.code = ((self.code & !HALF) << 1) | self.next_bit();
        }
        while self.high & QUARTER == 0 && self.low & QUARTER == QUARTER {
            self.high = ((self.high & !HALF) << 1) | HALF | 1;
            self.low = (self.low << 1) & !HALF;
            self.code = ((self.code - QUARTER) << 1) | self.next_bit();
        }
        sym
    }

    fn u8(&mut self) -> u8 {
        ((self.symbol(CONTEXT8) - 1) as u8).reverse_bits()
    }

    fn u16(&mut self) -> u16 {
        u16::from_le_bytes([self.u8(), self.u8()])
    }

    fn u32(&mut self) -> u32 {
        u32::from_le_bytes([self.u8(), self.u8(), self.u8(), self.u8()])
    }

    fn u64(&mut self) -> u64 {
        u64::from(self.u32()) | (u64::from(self.u32()) << 32)
    }

    fn f32(&mut self) -> f32 {
        f32::from_bits(self.u32())
    }

    fn string(&mut self) -> String {
        let n = self.u16();
        String::from_utf8((0..n).map(|_| self.u8()).collect()).unwrap()
    }

    fn compressed_u32(&mut self, ctx: u32) -> u32 {
        if ctx != CONTEXT8 && ctx < MAX_RANGE {
            match self.symbol(ctx) {
                0 => {
                    let v = self.u32();
                    self.contexts.add(ctx, v + 1);
                    v
                }
                s => s - 1,
            }
        } else {
            self.u32()
        }
    }
}

/// The blocks of a U3D file (or of a modifier chain's contents): type and data.
fn blocks(b: &[u8]) -> Vec<(u32, Vec<u8>)> {
    let word = |i: usize| u32::from_le_bytes(b[i..i + 4].try_into().unwrap()) as usize;
    let mut out = Vec::new();
    let mut i = 0;
    while i < b.len() {
        let (kind, size, meta) = (word(i) as u32, word(i + 4), word(i + 8));
        out.push((kind, b[i + 12..i + 12 + size].to_vec()));
        let pad = |n: usize| n.div_ceil(4) * 4;
        i += 12 + pad(size) + pad(meta);
    }
    out
}

/// A modifier chain's name, type and contained blocks.
fn open_chain(data: &[u8]) -> (String, u32, Vec<(u32, Vec<u8>)>) {
    let mut r = Reader::new(data);
    let (name, kind, attributes) = (r.string(), r.u32(), r.u32());
    assert_eq!(attributes, 0);
    let at = (2 + name.len() + 8).div_ceil(4) * 4;
    let count = u32::from_le_bytes(data[at..at + 4].try_into().unwrap()) as usize;
    let inner = blocks(&data[at + 4..]);
    assert_eq!(inner.len(), count);
    (name, kind, inner)
}

/// A base mesh continuation block read back; `None` for one with colours or texture
/// coordinates (whose corners depend on its declaration).
fn read_base_mesh(data: &[u8]) -> Option<(String, Mesh)> {
    let mut r = Reader::new(data);
    let name = r.string();
    assert_eq!(r.u32(), 0);
    let (faces, positions, normals) = (r.u32(), r.u32(), r.u32());
    if [r.u32(), r.u32(), r.u32()] != [0; 3] {
        return None;
    }
    let point = |r: &mut Reader| [r.f32(), r.f32(), r.f32()];
    let positions_v: Vec<[f32; 3]> = (0..positions).map(|_| point(&mut r)).collect();
    let normals_v: Vec<[f32; 3]> = (0..normals).map(|_| point(&mut r)).collect();
    let faces = (0..faces)
        .map(|_| {
            let shading = r.compressed_u32(SHADING);
            let mut f = Face {
                shading,
                positions: [0; 3],
                normals: [0; 3],
            };
            for k in 0..3 {
                f.positions[k] = r.compressed_u32(STATIC_FULL + positions);
                f.normals[k] = r.compressed_u32(STATIC_FULL + normals);
            }
            f
        })
        .collect();
    Some((
        name,
        Mesh {
            positions: positions_v,
            normals: normals_v,
            faces,
        },
    ))
}

#[test]
fn plain_values_are_coded_as_their_own_bytes() {
    let mut w = Writer::new();
    w.u32(0xDEAD_BEEF);
    w.f32(1.5);
    w.string("Box");
    w.u64(7);
    let mut want = Vec::new();
    want.extend_from_slice(&0xDEAD_BEEFu32.to_le_bytes());
    want.extend_from_slice(&1.5f32.to_le_bytes());
    want.extend_from_slice(&[3, 0, b'B', b'o', b'x']);
    want.extend_from_slice(&7u64.to_le_bytes());
    assert_eq!(w.finish(), want);
}

/// A small deterministic generator (xorshift).
fn numbers(seed: u64) -> impl FnMut() -> u64 {
    let mut s = seed;
    move || {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        s
    }
}

#[test]
fn compressed_values_decode_to_what_was_written() {
    // adaptive values with escapes and long runs (the histogram is halved past 0x1FFF), small
    // and largest compressed static ranges, ranges written uncompressed, and plain bytes and
    // floats in between, which go through the coder in mid-state
    let mut next = numbers(0x9E37_79B9_7F4A_7C15);
    let mut script: Vec<(u32, u32)> = Vec::new();
    for i in 0..30_000u32 {
        let r = next();
        let (ctx, v) = match r % 7 {
            0 => (
                SHADING,
                if i % 97 == 0 {
                    (r >> 8) as u32 % 300
                } else {
                    (r >> 8) as u32 % 3
                },
            ),
            1 => (STATIC_FULL + 5, (r >> 8) as u32 % 5),
            2 => (STATIC_FULL + 0x3FFE, (r >> 8) as u32 % 0x3FFE),
            3 => (STATIC_FULL + 0x3FFF, (r >> 8) as u32 % 0x3FFF),
            4 => (STATIC_FULL + 1_000_000, (r >> 8) as u32 % 1_000_000),
            5 => (2, (r >> 8) as u32 % 40),
            _ => (CONTEXT8, (r >> 8) as u32), // a plain U32
        };
        script.push((ctx, v));
    }
    let mut w = Writer::new();
    for &(ctx, v) in &script {
        if ctx == CONTEXT8 {
            w.u32(v);
            w.f32(v as f32);
        } else {
            w.compressed_u32(ctx, v);
        }
    }
    let bytes = w.finish();
    let mut r = Reader::new(&bytes);
    for (i, &(ctx, v)) in script.iter().enumerate() {
        if ctx == CONTEXT8 {
            assert_eq!((r.u32(), r.f32()), (v, v as f32), "value {i}");
        } else {
            assert_eq!(r.compressed_u32(ctx), v, "value {i} in context {ctx:#x}");
        }
    }
    assert_eq!(r.u32(), 0, "the flush");
    // the adaptive contexts compress: 3 likely values take well under a byte each
    let mut w = Writer::new();
    for i in 0..10_000u32 {
        w.compressed_u32(SHADING, i % 3);
    }
    assert!(w.finish().len() < 2_500);
}

/// The box of the U3D reference implementation's `box_base` sample: its positions, normals
/// (one per corner) and faces.
fn reference_box() -> Mesh {
    let positions = (0..8)
        .map(|i| {
            [
                if i & 1 == 0 { -20.0 } else { 20.0 },
                if i & 2 == 0 { -20.0 } else { 20.0 },
                if i & 4 == 0 { 0.0 } else { 40.0 },
            ]
        })
        .collect();
    let sides = [
        [0.0, 0.0, -1.0],
        [0.0, 0.0, 1.0],
        [0.0, -1.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [-1.0, 0.0, 0.0],
    ];
    let normals = sides.iter().flat_map(|n| [*n; 6]).collect();
    let corners = [
        [0, 2, 3],
        [3, 1, 0],
        [4, 5, 7],
        [7, 6, 4],
        [0, 1, 5],
        [5, 4, 0],
        [1, 3, 7],
        [7, 5, 1],
        [3, 2, 6],
        [6, 7, 3],
        [2, 0, 4],
        [4, 6, 2],
    ];
    let faces = corners
        .iter()
        .enumerate()
        .map(|(i, &positions)| {
            let n = 3 * i as u32;
            Face {
                shading: 0,
                positions,
                normals: [n, n + 1, n + 2],
            }
        })
        .collect();
    Mesh {
        positions,
        normals,
        faces,
    }
}

#[test]
fn the_box_base_mesh_is_coded_as_the_reference_encoder_codes_it() {
    // The reference implementation (IDTFConverter, Apache 2.0) wrote these bytes for this box:
    // the coded faces and the flush after the plain header, positions and normals. Checked byte
    // for byte against its box_base, box_part_base and surface_base samples (960 faces, ranges
    // of 482 positions and 2880 normals) when written.
    let block = base_mesh("LightBoxModel", &reference_box());
    assert_eq!(
        &block[..12],
        &[0x3B, 0xFF, 0xFF, 0xFF, 109, 2, 0, 0, 0, 0, 0, 0]
    );
    let data = &block[12..12 + 621];
    let faces: String = data[571..].iter().map(|b| format!("{b:02x}")).collect();
    assert_eq!(
        faces,
        "00000000009cef732e6442129a0a8ceaeaa31900286d76ced708257f325b59ba0557892482afea24\
         62423b00000000000000"
    );
    assert_eq!(
        read_base_mesh(data).unwrap(),
        ("LightBoxModel".into(), reference_box())
    );
}

fn grid(n: usize) -> TriMesh {
    let mut m = TriMesh::default();
    for j in 0..n {
        for i in 0..n {
            m.vertices
                .push(Vec3::new(i as f64, j as f64, ((i * j) % 7) as f64 * 0.1));
        }
    }
    for j in 0..n - 1 {
        for i in 0..n - 1 {
            let a = (j * n + i) as u32;
            let n = n as u32;
            m.triangles.push([a, a + 1, a + n + 1]);
            m.triangles.push([a, a + n + 1, a + n]);
        }
    }
    m
}

#[test]
fn a_scene_holds_a_node_chain_a_mesh_chain_a_shader_and_a_material_per_part() {
    let small = grid(3);
    // over 16382 positions: their indices go uncompressed; 33282 faces: the shading context's
    // histogram is halved on the way
    let big = grid(130);
    let empty = TriMesh::default();
    let mut smooth = grid(4);
    smooth.normals = vec![Vec3::new(0.0, 0.0, 2.0); smooth.vertices.len()];
    let parts = [
        Part {
            name: "Plate",
            mesh: &small,
            color: [0.8, 0.2, 0.1],
        },
        Part {
            name: "Nothing",
            mesh: &empty,
            color: [1.0; 3],
        },
        Part {
            name: "Plate",
            mesh: &big,
            color: [0.1, 0.2, 0.8],
        },
        Part {
            name: " ",
            mesh: &smooth,
            color: [0.5; 3],
        },
    ];
    let file = write(&parts);
    let all = blocks(&file);
    let kinds: Vec<u32> = all.iter().map(|b| b.0).collect();
    let part = [MODIFIER_CHAIN, MODIFIER_CHAIN, LIT_TEXTURE_SHADER, MATERIAL];
    let mut want = vec![FILE_HEADER];
    for _ in 0..3 {
        want.extend(part);
    }
    want.extend([CLOD_BASE_MESH; 3]);
    assert_eq!(kinds, want);
    // the header's sizes: everything before the base meshes is declared
    let mut r = Reader::new(&all[0].1);
    assert_eq!((r.u16(), r.u16(), r.u32()), (0, 0, 0));
    let declared = r.u32() as usize;
    assert_eq!(r.u64() as usize, file.len());
    assert_eq!(r.u32(), 106);
    assert_eq!(&file[declared..declared + 4], &CLOD_BASE_MESH.to_le_bytes());
    // the node chains: model node then shading modifier, named like the chain
    let names = ["Plate", "Plate (2)", "Part"];
    for (k, name) in names.iter().enumerate() {
        let (chain_name, kind, inner) = open_chain(&all[1 + 4 * k].1);
        assert_eq!((chain_name.as_str(), kind), (*name, 0));
        assert_eq!(
            inner.iter().map(|b| b.0).collect::<Vec<_>>(),
            [MODEL_NODE, SHADING_MODIFIER]
        );
        let mut r = Reader::new(&inner[0].1);
        assert_eq!(
            (r.string(), r.u32(), r.string()),
            (name.to_string(), 1, String::new())
        );
        let matrix: Vec<f32> = (0..16).map(|_| r.f32()).collect();
        assert_eq!(
            matrix,
            [1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.]
        );
        assert_eq!((r.string(), r.u32()), (format!("{name} mesh"), 3));
        let mut r = Reader::new(&inner[1].1);
        assert_eq!(
            (r.string(), r.u32(), r.u32(), r.u32(), r.u32()),
            (name.to_string(), 1, 15, 1, 1)
        );
        assert_eq!(r.string(), format!("{name} shader"));
        let (mesh_chain, kind, inner) = open_chain(&all[2 + 4 * k].1);
        assert_eq!((mesh_chain, kind), (format!("{name} mesh"), 1));
        assert_eq!(inner.len(), 1);
        assert_eq!(inner[0].0, CLOD_MESH);
        // the material in the part's colour
        let mut r = Reader::new(&all[4 + 4 * k].1);
        assert_eq!((r.string(), r.u32()), (format!("{name} shader"), 0x3F));
        let _ambient = [r.f32(), r.f32(), r.f32()];
        let colour = [r.f32(), r.f32(), r.f32()];
        assert_eq!(colour, parts[[0, 2, 3][k]].color);
    }
    // the meshes read back whole, the declarations agree on the sizes
    for (k, part) in [&small, &big, &smooth].iter().enumerate() {
        let (name, mesh) = read_base_mesh(&all[13 + k].1).unwrap();
        assert_eq!(name, format!("{} mesh", names[k]));
        assert_eq!(mesh, Mesh::of(part));
        let (_, _, inner) = open_chain(&all[2 + 4 * k].1);
        let mut r = Reader::new(&inner[0].1);
        r.string();
        let counts: Vec<u32> = (0..6).map(|_| r.u32()).collect();
        let n = mesh.positions.len() as u32;
        assert_eq!(
            counts,
            [
                0,
                0,
                mesh.faces.len() as u32,
                n,
                mesh.normals.len() as u32,
                0
            ]
        );
        for _ in 0..2 {
            r.u32();
        }
        assert_eq!(
            (r.u32(), r.u32(), r.u32(), r.u32(), r.u32(), r.u32()),
            (1, 0, 0, 0, n, n)
        );
    }
    // smooth parts keep their (unit) vertex normals; flat ones get one per triangle
    let flat = Mesh::of(&small);
    assert_eq!(flat.normals.len(), small.triangles.len());
    assert_eq!(flat.faces[1].normals, [1, 1, 1]);
    let smooth_mesh = Mesh::of(&smooth);
    assert_eq!(smooth_mesh.normals[0], [0.0, 0.0, 1.0]);
    assert_eq!(smooth_mesh.faces[2].normals, smooth_mesh.faces[2].positions);
}

#[test]
fn a_full_histogram_is_halved_as_the_reference_halves_it() {
    // counts worked by hand from the reference implementation's IFXHistogramDynamic::AddSymbol:
    // at 0x1FFF occurrences every count is halved (rounding down), then the escape gets 1 back
    let mut h = Contexts::default();
    for _ in 0..3 {
        h.add(SHADING, 2);
    }
    h.add(SHADING, 5);
    for _ in 0..8186 {
        h.add(SHADING, 1);
    }
    // escape 1, symbol 1: 8186, symbol 2: 3, symbol 5: 1
    assert_eq!(h.total(SHADING), 8191);
    assert_eq!(h.below(SHADING, 5), 8190);
    h.add(SHADING, 3);
    // halved: escape 0 + 1, symbol 1: 4093, symbol 2: 1, symbol 5: 0; then symbol 3 counted
    let f = |s| h.frequency(SHADING, s);
    assert_eq!([f(0), f(1), f(2), f(3), f(4), f(5)], [1, 4093, 1, 1, 0, 0]);
    assert_eq!(
        (h.total(SHADING), h.below(SHADING, 3), h.below(SHADING, 9)),
        (4096, 4095, 4096)
    );
}
