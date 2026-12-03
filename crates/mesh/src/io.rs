//! STL (binary + ASCII) and OBJ readers/writers.

use crate::{Error, TriMesh};
use nurbix_nurbs::Vec3;
use std::fmt::Write as _;

fn f32_le(b: &[u8]) -> f32 {
    f32::from_le_bytes([b[0], b[1], b[2], b[3]])
}

fn v3(b: &[u8]) -> Vec3 {
    Vec3::new(
        f32_le(&b[0..4]) as f64,
        f32_le(&b[4..8]) as f64,
        f32_le(&b[8..12]) as f64,
    )
}

/// Binary STL (little endian, 80-byte header). Facet normals are computed from geometry.
pub fn write_stl_binary(mesh: &TriMesh) -> Vec<u8> {
    let mut out = Vec::with_capacity(84 + 50 * mesh.triangles.len());
    let mut header = [0u8; 80];
    let tag = b"Nurbix binary STL";
    header[..tag.len()].copy_from_slice(tag);
    out.extend_from_slice(&header);
    out.extend_from_slice(&(mesh.triangles.len() as u32).to_le_bytes());
    for t in 0..mesh.triangles.len() {
        let n = mesh.face_normal(t).unwrap_or(Vec3::ZERO);
        for v in std::iter::once(n).chain(mesh.triangle_vertices(t)) {
            for c in [v.x, v.y, v.z] {
                out.extend_from_slice(&(c as f32).to_le_bytes());
            }
        }
        out.extend_from_slice(&[0, 0]);
    }
    out
}

pub fn write_stl_ascii(mesh: &TriMesh, name: &str) -> String {
    let mut s = format!("solid {name}\n");
    for t in 0..mesh.triangles.len() {
        let n = mesh.face_normal(t).unwrap_or(Vec3::ZERO);
        let _ = writeln!(
            s,
            "  facet normal {:e} {:e} {:e}\n    outer loop",
            n.x, n.y, n.z
        );
        for v in mesh.triangle_vertices(t) {
            let _ = writeln!(s, "      vertex {:e} {:e} {:e}", v.x, v.y, v.z);
        }
        s.push_str("    endloop\n  endfacet\n");
    }
    let _ = writeln!(s, "endsolid {name}");
    s
}

/// Read STL, auto-detecting binary vs ASCII. Vertices are welded exactly
/// (identical coordinates are shared).
pub fn read_stl(data: &[u8]) -> Result<TriMesh, Error> {
    let binary_len = (data.len() >= 84)
        .then(|| u32::from_le_bytes([data[80], data[81], data[82], data[83]]) as usize)
        .filter(|&n| data.len() == 84 + 50 * n);
    let tris: Vec<[Vec3; 3]> = if let Some(n) = binary_len {
        (0..n)
            .map(|i| {
                let o = 84 + 50 * i + 12;
                [v3(&data[o..]), v3(&data[o + 12..]), v3(&data[o + 24..])]
            })
            .collect()
    } else {
        parse_ascii_stl(
            std::str::from_utf8(data).map_err(|_| Error::Parse("not valid STL".into()))?,
        )?
    };
    let mut m = TriMesh::default();
    for t in tris {
        let base = m.vertices.len() as u32;
        m.vertices.extend(t);
        m.triangles.push([base, base + 1, base + 2]);
    }
    m.weld(1e-9);
    Ok(m)
}

fn parse_ascii_stl(text: &str) -> Result<Vec<[Vec3; 3]>, Error> {
    if !text.trim_start().starts_with("solid") {
        return Err(Error::Parse("missing 'solid' header".into()));
    }
    let mut verts = Vec::new();
    for line in text.lines() {
        let mut it = line.split_whitespace();
        if it.next() == Some("vertex") {
            let c: Result<Vec<f64>, _> = it.map(str::parse::<f64>).collect();
            match c.as_deref() {
                Ok([x, y, z]) => verts.push(Vec3::new(*x, *y, *z)),
                _ => return Err(Error::Parse(format!("bad vertex line: {line}"))),
            }
        }
    }
    if verts.len() % 3 != 0 {
        return Err(Error::Parse("vertex count not a multiple of 3".into()));
    }
    Ok(verts.chunks(3).map(|c| [c[0], c[1], c[2]]).collect())
}

pub fn write_obj(mesh: &TriMesh) -> String {
    let mut s = String::from("# Nurbix OBJ\n");
    for v in &mesh.vertices {
        let _ = writeln!(s, "v {} {} {}", v.x, v.y, v.z);
    }
    let with_n = mesh.normals.len() == mesh.vertices.len();
    for n in mesh.normals.iter().filter(|_| with_n) {
        let _ = writeln!(s, "vn {} {} {}", n.x, n.y, n.z);
    }
    for t in &mesh.triangles {
        let [a, b, c] = t.map(|i| i + 1);
        if with_n {
            let _ = writeln!(s, "f {a}//{a} {b}//{b} {c}//{c}");
        } else {
            let _ = writeln!(s, "f {a} {b} {c}");
        }
    }
    s
}

/// Minimal OBJ reader: `v`, `vn` and polygonal `f` (fan-triangulated).
pub fn read_obj(text: &str) -> Result<TriMesh, Error> {
    let mut m = TriMesh::default();
    let mut normals = Vec::new();
    for (ln, line) in text.lines().enumerate() {
        let mut it = line.split_whitespace();
        let bad = || Error::Parse(format!("line {}: {line}", ln + 1));
        match it.next() {
            Some(k @ ("v" | "vn")) => {
                let c: Vec<f64> = it
                    .take(3)
                    .map(|x| x.parse().map_err(|_| bad()))
                    .collect::<Result<_, _>>()?;
                if c.len() != 3 {
                    return Err(bad());
                }
                let p = Vec3::new(c[0], c[1], c[2]);
                if k == "v" {
                    m.vertices.push(p)
                } else {
                    normals.push(p)
                }
            }
            Some("f") => {
                let idx: Vec<u32> = it
                    .map(|tok| {
                        let i: i64 = tok
                            .split('/')
                            .next()
                            .unwrap_or("")
                            .parse()
                            .map_err(|_| bad())?;
                        let n = m.vertices.len() as i64;
                        let r = if i < 0 { n + i } else { i - 1 };
                        (0..n).contains(&r).then_some(r as u32).ok_or_else(bad)
                    })
                    .collect::<Result<_, _>>()?;
                if idx.len() < 3 {
                    return Err(bad());
                }
                for k in 1..idx.len() - 1 {
                    m.triangles.push([idx[0], idx[k], idx[k + 1]]);
                }
            }
            _ => {}
        }
    }
    if normals.len() == m.vertices.len() {
        m.normals = normals;
    }
    Ok(m)
}
