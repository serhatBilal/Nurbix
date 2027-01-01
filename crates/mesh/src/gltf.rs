//! glTF 2.0 binary (`.glb`) writing: one mesh per object with its colour, for web viewers and
//! presentation tools. Positions in millimetres with Z up become glTF's metres with Y up.

use crate::mesh::TriMesh;
use crate::render::Material;
use nurbix_nurbs::Vec3;

/// One object of a glTF file.
pub struct Object<'a> {
    pub name: &'a str,
    /// Millimetres, Z up. Its normals are used when there is one per vertex, else computed.
    pub mesh: &'a TriMesh,
    /// sRGB colour (written linear, as glTF wants).
    pub color: [f32; 3],
    /// What its triangles are of in place of the colour: the finishes, and which of them each
    /// triangle has. None for a body of one colour.
    pub skins: &'a [Material],
    pub of: &'a [u32],
}

/// A material's description: glass as something partly see-through, a lamp as its own light.
fn material(name: &str, m: &Material) -> String {
    let three = |c: [f64; 3]| c.map(|x| json_f32(x as f32)).join(",");
    let mut out = format!(
        "{{\"name\":{},\"pbrMetallicRoughness\":{{\"baseColorFactor\":[{},{}],\"metallicFactor\":{},\"roughnessFactor\":{}}}",
        json_str(name),
        three(m.color.map(|x| x.clamp(0.0, 1.0))),
        json_f32((1.0 - 0.85 * m.clear.clamp(0.0, 1.0)) as f32),
        json_f32(m.metallic.clamp(0.0, 1.0) as f32),
        json_f32(m.roughness.clamp(0.0, 1.0) as f32),
    );
    if m.glow > 0.0 {
        let own = m.color.map(|x| (x * m.glow).clamp(0.0, 1.0));
        out.push_str(&format!(",\"emissiveFactor\":[{}]", three(own)));
    }
    if m.clear > 0.0 {
        out.push_str(",\"alphaMode\":\"BLEND\",\"doubleSided\":true");
    }
    out.push('}');
    out
}

/// The triangles of each finish of an object, and the finish.
fn groups(o: &Object) -> Vec<(Material, Vec<[u32; 3]>)> {
    let all = &o.mesh.triangles;
    if o.skins.is_empty() || o.of.len() != all.len() {
        let [r, g, b] = o.color.map(|c| srgb_to_linear(c) as f64);
        let plain = Material {
            color: [r, g, b],
            roughness: 0.5,
            ..Material::default()
        };
        return vec![(plain, all.clone())];
    }
    let mut out: Vec<(Material, Vec<[u32; 3]>)> = Vec::new();
    // (the group of each skin: faces of one finish go together)
    let mut at = vec![usize::MAX; o.skins.len()];
    for (t, k) in all.iter().zip(o.of) {
        let k = (*k as usize).min(o.skins.len() - 1);
        if at[k] == usize::MAX {
            let same = out.iter().position(|(m, _)| *m == o.skins[k]);
            at[k] = same.unwrap_or_else(|| {
                out.push((o.skins[k], Vec::new()));
                out.len() - 1
            });
        }
        out[at[k]].1.push(*t);
    }
    out
}

/// A model point (mm, Z up) as glTF has it (m, Y up).
fn to_gltf(v: Vec3) -> [f32; 3] {
    // `+ 0.0` keeps -0 out of the file
    [v.x * 1e-3, v.z * 1e-3, -v.y * 1e-3].map(|x| x as f32 + 0.0)
}

/// A model direction as glTF has it, of unit length.
fn dir_to_gltf(n: Vec3) -> [f32; 3] {
    let l = n.length();
    if l > 1e-300 && l.is_finite() {
        [n.x / l, n.z / l, -n.y / l].map(|x| x as f32 + 0.0)
    } else {
        [0.0, 1.0, 0.0]
    }
}

fn srgb_to_linear(c: f32) -> f32 {
    let c = c.clamp(0.0, 1.0);
    if c <= 0.04045 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

/// A JSON string literal.
fn json_str(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// A float as JSON (finite; shortest form that reads back the same).
fn json_f32(x: f32) -> String {
    if x.is_finite() {
        format!("{x:?}")
    } else {
        "0.0".into()
    }
}

/// Binary data and the views into it.
#[derive(Default)]
struct Buffer {
    bin: Vec<u8>,
    views: Vec<String>,
}

impl Buffer {
    /// Appends `bytes` (4-byte aligned) as a buffer view for `target`; returns its index.
    fn view(&mut self, bytes: &[u8], target: u32) -> usize {
        while !self.bin.len().is_multiple_of(4) {
            self.bin.push(0);
        }
        let offset = self.bin.len();
        self.bin.extend_from_slice(bytes);
        self.views.push(format!(
            "{{\"buffer\":0,\"byteOffset\":{offset},\"byteLength\":{},\"target\":{target}}}",
            bytes.len()
        ));
        self.views.len() - 1
    }
}

const ARRAY_BUFFER: u32 = 34962;
const ELEMENT_ARRAY_BUFFER: u32 = 34963;
const FLOAT: u32 = 5126;
const UNSIGNED_INT: u32 = 5125;

/// The objects as one glTF 2.0 binary file: a node and a mesh per object with triangles, and a
/// material per finish it has. Objects without triangles are left out.
pub fn write_glb(objects: &[Object]) -> Vec<u8> {
    let mut buf = Buffer::default();
    let (mut accessors, mut meshes, mut materials, mut nodes) =
        (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for o in objects {
        let m = o.mesh;
        if m.triangles.is_empty() || m.vertices.is_empty() {
            continue;
        }
        let computed;
        let normals: &[Vec3] = if m.normals.len() == m.vertices.len() {
            &m.normals
        } else {
            let mut c = m.clone();
            c.compute_normals();
            computed = c.normals;
            &computed
        };
        let pos: Vec<[f32; 3]> = m.vertices.iter().map(|v| to_gltf(*v)).collect();
        let (mut lo, mut hi) = ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]);
        for p in &pos {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        let floats = |v: &[[f32; 3]]| -> Vec<u8> {
            v.iter()
                .flat_map(|p| p.iter().flat_map(|x| x.to_le_bytes()))
                .collect()
        };
        let nrm: Vec<[f32; 3]> = normals.iter().map(|n| dir_to_gltf(*n)).collect();
        let vp = buf.view(&floats(&pos), ARRAY_BUFFER);
        let vn = buf.view(&floats(&nrm), ARRAY_BUFFER);
        let a = accessors.len();
        let triple = |v: [f32; 3]| v.map(json_f32).join(",");
        accessors.push(format!(
            "{{\"bufferView\":{vp},\"componentType\":{FLOAT},\"count\":{},\"type\":\"VEC3\",\"min\":[{}],\"max\":[{}]}}",
            pos.len(),
            triple(lo),
            triple(hi)
        ));
        accessors.push(format!(
            "{{\"bufferView\":{vn},\"componentType\":{FLOAT},\"count\":{},\"type\":\"VEC3\"}}",
            nrm.len()
        ));
        let k = meshes.len();
        let mut primitives = Vec::new();
        for (of, triangles) in groups(o) {
            let idx: Vec<u8> = triangles
                .iter()
                .flat_map(|t| t.iter().flat_map(|i| i.to_le_bytes()))
                .collect();
            let vi = buf.view(&idx, ELEMENT_ARRAY_BUFFER);
            primitives.push(format!(
                "{{\"attributes\":{{\"POSITION\":{a},\"NORMAL\":{}}},\"indices\":{},\"material\":{}}}",
                a + 1,
                accessors.len(),
                materials.len()
            ));
            accessors.push(format!(
                "{{\"bufferView\":{vi},\"componentType\":{UNSIGNED_INT},\"count\":{},\"type\":\"SCALAR\"}}",
                triangles.len() * 3
            ));
            materials.push(material(o.name, &of));
        }
        meshes.push(format!(
            "{{\"name\":{},\"primitives\":[{}]}}",
            json_str(o.name),
            primitives.join(",")
        ));
        nodes.push(format!("{{\"name\":{},\"mesh\":{k}}}", json_str(o.name)));
    }
    while !buf.bin.len().is_multiple_of(4) {
        buf.bin.push(0);
    }
    let scene_nodes: Vec<String> = (0..nodes.len()).map(|i| i.to_string()).collect();
    let mut json = format!(
        "{{\"asset\":{{\"version\":\"2.0\",\"generator\":\"Nurbix\"}},\"scene\":0,\"scenes\":[{{\"nodes\":[{}]}}],\"nodes\":[{}],\"meshes\":[{}],\"materials\":[{}],\"accessors\":[{}],\"bufferViews\":[{}],\"buffers\":[{{\"byteLength\":{}}}]}}",
        scene_nodes.join(","),
        nodes.join(","),
        meshes.join(","),
        materials.join(","),
        accessors.join(","),
        buf.views.join(","),
        buf.bin.len()
    );
    while !json.len().is_multiple_of(4) {
        json.push(' ');
    }
    let total = 12 + 8 + json.len() + 8 + buf.bin.len();
    let mut out = Vec::with_capacity(total);
    out.extend_from_slice(b"glTF");
    out.extend_from_slice(&2u32.to_le_bytes());
    out.extend_from_slice(&(total as u32).to_le_bytes());
    out.extend_from_slice(&(json.len() as u32).to_le_bytes());
    out.extend_from_slice(b"JSON");
    out.extend_from_slice(json.as_bytes());
    out.extend_from_slice(&(buf.bin.len() as u32).to_le_bytes());
    out.extend_from_slice(b"BIN\0");
    out.extend_from_slice(&buf.bin);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn u32_at(b: &[u8], at: usize) -> usize {
        u32::from_le_bytes(b[at..at + 4].try_into().unwrap()) as usize
    }

    fn f32_at(b: &[u8], at: usize) -> f32 {
        f32::from_le_bytes(b[at..at + 4].try_into().unwrap())
    }

    /// A tetrahedron 10 mm along each axis.
    fn tetra() -> TriMesh {
        TriMesh {
            vertices: vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(10.0, 0.0, 0.0),
                Vec3::new(0.0, 10.0, 0.0),
                Vec3::new(0.0, 0.0, 10.0),
            ],
            normals: Vec::new(),
            triangles: vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
        }
    }

    #[test]
    fn a_glb_has_its_header_chunks_and_buffer_in_step() {
        let mesh = tetra();
        let glb = write_glb(&[Object {
            name: "Part \"A\"",
            mesh: &mesh,
            color: [1.0, 0.5, 0.0],
            skins: &[],
            of: &[],
        }]);
        assert_eq!(&glb[0..4], b"glTF");
        assert_eq!(u32_at(&glb, 4), 2);
        assert_eq!(u32_at(&glb, 8), glb.len());
        let json_len = u32_at(&glb, 12);
        assert_eq!(&glb[16..20], b"JSON");
        assert_eq!(json_len % 4, 0);
        let json = std::str::from_utf8(&glb[20..20 + json_len]).unwrap();
        let bin_at = 20 + json_len;
        let bin_len = u32_at(&glb, bin_at);
        assert_eq!(&glb[bin_at + 4..bin_at + 8], b"BIN\0");
        assert_eq!(bin_at + 8 + bin_len, glb.len());
        assert!(json.contains(&format!("\"buffers\":[{{\"byteLength\":{bin_len}}}]")));
        // 4 positions and normals, 12 indices; the name escaped
        assert!(
            json.contains("\"count\":4,\"type\":\"VEC3\",\"min\""),
            "{json}"
        );
        assert!(json.contains("\"count\":12,\"type\":\"SCALAR\""), "{json}");
        assert!(json.contains("\"name\":\"Part \\\"A\\\"\""), "{json}");
        // sRGB 0.5 is about 0.214 linear
        assert!(json.contains("\"baseColorFactor\":[1.0,0.21404"), "{json}");
    }

    #[test]
    fn millimetres_with_z_up_become_metres_with_y_up() {
        let mesh = tetra();
        let glb = write_glb(&[Object {
            name: "t",
            mesh: &mesh,
            color: [0.5; 3],
            skins: &[],
            of: &[],
        }]);
        let json_len = u32_at(&glb, 12);
        let bin = 20 + json_len + 8;
        // the fourth vertex, 10 mm up Z, is 0.01 m up Y
        let v3 = bin + 3 * 12;
        assert_eq!(
            [f32_at(&glb, v3), f32_at(&glb, v3 + 4), f32_at(&glb, v3 + 8)],
            [0.0, 0.01, 0.0]
        );
        // the third, 10 mm along Y, is 0.01 m along -Z
        let v2 = bin + 2 * 12;
        assert_eq!(f32_at(&glb, v2 + 8), -0.01);
        let json = std::str::from_utf8(&glb[20..20 + json_len]).unwrap();
        assert!(
            json.contains("\"min\":[0.0,0.0,-0.01],\"max\":[0.01,0.01,0.0]"),
            "{json}"
        );
    }

    #[test]
    fn objects_without_triangles_are_left_out() {
        let empty = TriMesh::default();
        let mesh = tetra();
        let glb = write_glb(&[
            Object {
                name: "empty",
                mesh: &empty,
                color: [0.5; 3],
                skins: &[],
                of: &[],
            },
            Object {
                name: "t",
                mesh: &mesh,
                color: [0.5; 3],
                skins: &[],
                of: &[],
            },
        ]);
        let json_len = u32_at(&glb, 12);
        let json = std::str::from_utf8(&glb[20..20 + json_len]).unwrap();
        assert!(json.contains("\"scenes\":[{\"nodes\":[0]}]"), "{json}");
        assert!(!json.contains("empty"), "{json}");
    }

    #[test]
    fn faces_of_other_finishes_are_primitives_of_their_own() {
        let m = tetra();
        let glass = Material {
            clear: 1.0,
            ..Material::default()
        };
        let lamp = Material {
            color: [1.0, 0.5, 0.0],
            glow: 2.0,
            ..Material::default()
        };
        let n = m.triangles.len() as u32;
        let of: Vec<u32> = (0..n).map(|t| t % 3).collect();
        let glb = write_glb(&[Object {
            name: "lamp",
            mesh: &m,
            color: [1.0; 3],
            skins: &[glass, lamp, glass],
            of: &of,
        }]);
        let json = &glb[20..20 + u32_at(&glb, 12)];
        let json = std::str::from_utf8(json).unwrap();
        // two finishes, each with its own triangles, on the same points
        assert_eq!(json.matches("\"indices\"").count(), 2);
        assert_eq!(json.matches("\"alphaMode\":\"BLEND\"").count(), 1);
        assert!(json.contains("\"emissiveFactor\":[1.0,1.0,0.0]"), "{json}");
        let lit = (0..n).filter(|t| t % 3 == 1).count() * 3;
        for count in [lit, 3 * n as usize - lit] {
            assert!(json.contains(&format!("\"count\":{count},\"type\":\"SCALAR\"")));
        }
    }
}
